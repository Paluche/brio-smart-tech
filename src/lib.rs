//! Drive a BRIO Smart Tech Sound engine over Bluetooth Low Energy.
//!
//! [`BrioSmartTech::new`] looks for an engine with a Bluetooth adapter and
//! connects to it. The engine then takes commands: drive, stop, switch its
//! lights to a color, change its sound theme.

use std::pin::Pin;

use btleplug::api::Central;
use btleplug::api::CharPropFlags;
use btleplug::api::Characteristic;
use btleplug::api::Peripheral as _;
use btleplug::api::ScanFilter;
use btleplug::api::ValueNotification;
use btleplug::api::WriteType;
use btleplug::platform::Adapter;
use btleplug::platform::Peripheral;
use futures::stream::Stream;
use futures::stream::StreamExt;
use strum::EnumIter;
use tokio::task;
use tokio::time::Duration;
use tokio::time::sleep;
use tracing::debug;
use tracing::info;
use tracing::warn;
use uuid::Uuid;

/// Service of the engine, which carries its characteristics.
pub const SERVICE_UUID: Uuid = Uuid::from_u128(0xb11b_0001_bf9b_4a20_ba07_9218_fec5_77d7);
/// Characteristic taking the commands.
const CONTROL_POINT_UUID: Uuid = Uuid::from_u128(0xb11b_0002_bf9b_4a20_ba07_9218_fec5_77d7);
/// Characteristic notifying the state of the engine.
const NOTIFICATION_UUID: Uuid = Uuid::from_u128(0xb11b_0003_bf9b_4a20_ba07_9218_fec5_77d7);
/// Part of the name the engine advertises.
const LOCAL_NAME: &str = "Smart 2.0";
/// First byte of every frame, command or notification.
const FRAME_START: u8 = 0xaa;
/// Time given to the scan to collect the advertising devices.
const SCAN_WARM_UP: Duration = Duration::from_secs(2);
/// Interval between two looks at the devices found by the scan.
const SCAN_INTERVAL: Duration = Duration::from_millis(500);

/// Highest speed of the engine, the lowest being 1.
pub const MAX_SPEED: u8 = 7;
/// Highest intensity of the lights, the lowest being 0.
pub const MAX_INTENSITY: u8 = 15;

/// Error of a communication with the engine.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The Bluetooth stack failed.
    #[error(transparent)]
    Bluetooth(#[from] btleplug::Error),
    /// The engine lacks the characteristic that takes the commands.
    #[error("the engine has no command characteristic")]
    NoCommandCharacteristic,
    /// The characteristic meant to notify the state of the engine does not.
    #[error("the notification characteristic of the engine does not notify")]
    NotificationNotSupported,
    /// The speed is out of 1 to [`MAX_SPEED`].
    #[error("speed {0} is out of 1 to {MAX_SPEED}")]
    InvalidSpeed(u8),
    /// The light intensity is out of 0 to [`MAX_INTENSITY`].
    #[error("light intensity {0} is out of 0 to {MAX_INTENSITY}")]
    InvalidIntensity(u8),
}

/// Result of a communication with the engine.
pub type Result<T> = std::result::Result<T, Error>;

/// Color of the lights of the engine.
#[derive(Debug, Clone, Copy, EnumIter)]
pub enum Color {
    /// Lights off.
    Off,
    /// Yellow.
    Yellow,
    /// Orange.
    Orange,
    /// Red.
    Red,
    /// Pink.
    Pink,
    /// Purple.
    Purple,
    /// Blue.
    Blue,
    /// Light blue.
    LightBlue,
    /// Cyan.
    Cyan,
    /// Green.
    Green,
    /// White.
    White,
    /// Red, as when the engine drives backward.
    RedBackward,
}

impl Color {
    /// Gives the command value of the color at an intensity, from 0 to
    /// [`MAX_INTENSITY`].
    fn get_command_value(self, intensity: u8) -> Result<u8> {
        if intensity > MAX_INTENSITY {
            return Err(Error::InvalidIntensity(intensity));
        }
        let index: u8 = match self {
            Self::Off => 0,
            Self::Yellow => 1,
            Self::Orange => 2,
            Self::Red => 3,
            Self::Pink => 4,
            Self::Purple => 5,
            Self::Blue => 6,
            Self::LightBlue => 7,
            Self::Cyan => 8,
            Self::Green => 9,
            Self::White => 10,
            Self::RedBackward => 11,
        };
        Ok(index * 16 + intensity)
    }

    /// Gives the color that follows, back to [`Color::Off`] after the last.
    #[must_use]
    pub fn next(&self) -> Self {
        match self {
            Self::Off => Self::Yellow,
            Self::Yellow => Self::Orange,
            Self::Orange => Self::Red,
            Self::Red => Self::Pink,
            Self::Pink => Self::Purple,
            Self::Purple => Self::Blue,
            Self::Blue => Self::LightBlue,
            Self::LightBlue => Self::Cyan,
            Self::Cyan => Self::Green,
            Self::Green => Self::White,
            Self::White => Self::RedBackward,
            Self::RedBackward => Self::Off,
        }
    }
}

/// Set of sounds the engine plays.
#[derive(Debug, Clone, Copy, EnumIter)]
pub enum SoundTheme {
    /// Honk.
    Honk,
    /// Whistle.
    Whistle,
    /// Horn.
    Horn,
    /// Spaceship.
    Spaceship,
}

impl SoundTheme {
    /// Gives the command value of the theme.
    #[must_use]
    pub fn get_command_value(&self) -> u8 {
        0xf0 + match self {
            Self::Honk => 0,
            Self::Whistle => 1,
            Self::Horn => 2,
            Self::Spaceship => 3,
        }
    }

    /// Reads a theme from a value of a notification, the themes counting from
    /// `offset`, or gives `None` for a value out of them.
    ///
    /// Known offsets:
    /// - eff1 0x15
    /// - eff2 0x1d
    /// - eff3 0x11
    /// - eff4 0x19
    #[must_use]
    pub fn from_u8(value: u8, offset: u8) -> Option<Self> {
        match value.checked_sub(offset)? {
            0 => Some(Self::Honk),
            1 => Some(Self::Whistle),
            2 => Some(Self::Horn),
            3 => Some(Self::Spaceship),
            _ => None,
        }
    }
}

/// Connection to an engine.
pub struct BrioSmartTech {
    /// The engine.
    peripheral: Peripheral,
    /// Characteristic taking the commands.
    cmd_char: Characteristic,
}

/// Computes the checksum of a frame: the byte that, added to the length of the
/// payload and to each byte of it, gives 0 modulo 256.
fn compute_checksum(payload: &[u8]) -> u8 {
    // Only the length modulo 256 counts.
    let length = payload.len().to_le_bytes()[0];
    let sum = payload
        .iter()
        .fold(length, |sum, byte| sum.wrapping_add(*byte));
    sum.wrapping_neg()
}

/// Builds the frame of a command: its start, the length of the payload, the
/// payload and its checksum.
fn command_data(payload: &[u8]) -> Vec<u8> {
    let length = u8::try_from(payload.len()).expect("the commands have a few bytes of payload");
    let mut data = vec![FRAME_START, length];
    data.extend_from_slice(payload);
    data.push(compute_checksum(payload));
    data
}

/// Reads the payload of a frame, or gives `None` for a malformed frame.
fn parse_frame(frame: &[u8]) -> Option<&[u8]> {
    let [FRAME_START, length, rest @ ..] = frame else {
        return None;
    };
    let (payload, checksum) = rest.split_at_checked(usize::from(*length))?;
    (checksum == [compute_checksum(payload)]).then_some(payload)
}

/// Logs the notifications of the engine, until it is disconnected.
async fn log_notifications(
    mut notifications: Pin<Box<dyn Stream<Item = ValueNotification> + Send>>,
) {
    while let Some(notification) = notifications.next().await {
        if let Some(payload) = parse_frame(&notification.value) {
            debug!("Notified {payload:02x?}");
        } else {
            warn!("Malformed notification {:02x?}", notification.value);
        }
    }
}

/// Gives the speed if it is within 1 to [`MAX_SPEED`].
fn check_speed(speed: u8) -> Result<u8> {
    if (1..=MAX_SPEED).contains(&speed) {
        Ok(speed)
    } else {
        Err(Error::InvalidSpeed(speed))
    }
}

impl BrioSmartTech {
    /// Scans with `central` for an engine, connects to it, and logs its
    /// notifications.
    ///
    /// The search lasts until an engine is found, and the scan stops then.
    ///
    /// # Errors
    ///
    /// Fails when the Bluetooth stack fails, or when the engine found lacks
    /// the characteristics of the protocol.
    pub async fn new(central: &Adapter) -> Result<Self> {
        info!("Scanning for devices with service UUID: {SERVICE_UUID}");
        central
            .start_scan(ScanFilter {
                services: vec![SERVICE_UUID],
            })
            .await?;

        sleep(SCAN_WARM_UP).await;
        let peripheral = loop {
            if let Some(peripheral) = Self::find(central).await? {
                break peripheral;
            }
            sleep(SCAN_INTERVAL).await;
        };

        central.stop_scan().await?;
        Self::connect(peripheral).await
    }

    /// Gives the first device that advertises the name of an engine, among the
    /// devices a scan of `central` found, if any.
    ///
    /// The scan is left to the caller: one filtered on [`SERVICE_UUID`] finds
    /// the engines alone. A device that vanishes while it is looked at is
    /// skipped.
    ///
    /// # Errors
    ///
    /// Fails when the devices of `central` cannot be listed.
    pub async fn find(central: &Adapter) -> Result<Option<Peripheral>> {
        for peripheral in central.peripherals().await? {
            match peripheral.properties().await {
                Ok(Some(properties))
                    if properties
                        .local_name
                        .as_deref()
                        .is_some_and(|name| name.contains(LOCAL_NAME)) =>
                {
                    return Ok(Some(peripheral));
                }
                Ok(_) => {}
                Err(error) => debug!("Skipping device {}: {error}", peripheral.id()),
            }
        }
        Ok(None)
    }

    /// Connects to an engine, such as one [`BrioSmartTech::find`] gave, and
    /// logs its notifications.
    ///
    /// # Errors
    ///
    /// Fails when the Bluetooth stack fails, or when the engine lacks the
    /// characteristics of the protocol.
    pub async fn connect(peripheral: Peripheral) -> Result<Self> {
        peripheral.connect().await?;
        peripheral.discover_services().await?;

        let characteristics = peripheral.characteristics();
        for characteristic in &characteristics {
            debug!("Characteristic {}", characteristic.uuid);
        }
        let cmd_char = characteristics
            .iter()
            .find(|characteristic| characteristic.uuid == CONTROL_POINT_UUID)
            .cloned()
            .ok_or(Error::NoCommandCharacteristic)?;
        if let Some(notification) = characteristics
            .iter()
            .find(|characteristic| characteristic.uuid == NOTIFICATION_UUID)
        {
            if !notification.properties.contains(CharPropFlags::NOTIFY) {
                return Err(Error::NotificationNotSupported);
            }
            peripheral.subscribe(notification).await?;
        }

        task::spawn(log_notifications(peripheral.notifications().await?));

        Ok(Self {
            peripheral,
            cmd_char,
        })
    }

    /// Tells whether the engine is still connected.
    ///
    /// # Errors
    ///
    /// Fails when the Bluetooth stack cannot tell.
    pub async fn is_connected(&self) -> Result<bool> {
        Ok(self.peripheral.is_connected().await?)
    }

    /// Disconnects from the engine, which then advertises again for the next
    /// connection.
    ///
    /// # Errors
    ///
    /// Fails when the Bluetooth stack cannot disconnect.
    pub async fn disconnect(&self) -> Result<()> {
        Ok(self.peripheral.disconnect().await?)
    }

    /// Sends a command with its payload.
    async fn write_command(&self, payload: &[u8]) -> Result<()> {
        self.peripheral
            .write(
                &self.cmd_char,
                &command_data(payload),
                WriteType::WithoutResponse,
            )
            .await?;
        Ok(())
    }

    /// Sets the speed with its raw value: 0 stops, 2 to 8 drive forward, 0x12
    /// to 0x18 drive backward.
    ///
    /// # Errors
    ///
    /// Fails when the command cannot be sent.
    pub async fn set_speed(&self, speed: u8) -> Result<()> {
        self.write_command(&[0x01, speed]).await
    }

    /// Drives forward at `speed`, from 1 to [`MAX_SPEED`].
    ///
    /// # Errors
    ///
    /// Fails when the speed is out of range or the command cannot be sent.
    pub async fn forward(&self, speed: u8) -> Result<()> {
        self.set_speed(check_speed(speed)? + 1).await
    }

    /// Drives backward at `speed`, from 1 to [`MAX_SPEED`].
    ///
    /// # Errors
    ///
    /// Fails when the speed is out of range or the command cannot be sent.
    pub async fn backward(&self, speed: u8) -> Result<()> {
        self.set_speed(check_speed(speed)? + 0x11).await
    }

    /// Stops the engine.
    ///
    /// # Errors
    ///
    /// Fails when the command cannot be sent.
    pub async fn stop(&self) -> Result<()> {
        self.set_speed(0).await
    }

    /// Switches the lights to `color` at `intensity`, from 0 to
    /// [`MAX_INTENSITY`].
    ///
    /// # Errors
    ///
    /// Fails when the intensity is out of range or the command cannot be
    /// sent.
    pub async fn set_color(&self, color: Color, intensity: u8) -> Result<()> {
        self.write_command(&[0x02, color.get_command_value(intensity)?])
            .await
    }

    /// Changes the set of sounds the engine plays.
    ///
    /// # Errors
    ///
    /// Fails when the command cannot be sent.
    pub async fn set_sound_theme(&self, sound_theme: SoundTheme) -> Result<()> {
        self.write_command(&[0x56, 0xaa, sound_theme.get_command_value()])
            .await
    }
}

#[cfg(test)]
mod tests {
    use strum::IntoEnumIterator;

    use super::*;

    /// Gives the command value of a color, at an intensity in range.
    fn color_value(color: Color, intensity: u8) -> u8 {
        color
            .get_command_value(intensity)
            .expect("the intensity is in range")
    }

    #[test]
    fn test_chksum() {
        assert_eq!(
            command_data(&[0x02, color_value(Color::Blue, 15)]),
            vec![0xaa, 0x02, 0x02, 0x6f, 0x8d]
        );
        assert_eq!(
            command_data(&[0x02, color_value(Color::LightBlue, 15)]),
            vec![0xaa, 0x02, 0x02, 0x7f, 0x7d]
        );

        assert_eq!(
            command_data(&[0x01, 0x00]),
            vec![0xaa, 0x02, 0x01, 0x00, 0xfd]
        );
    }

    #[test]
    fn sound_theme_from_u8_reads_every_theme() {
        for (index, theme) in SoundTheme::iter().enumerate() {
            let value = 0x15 + u8::try_from(index).expect("there are four themes");
            assert_eq!(
                SoundTheme::from_u8(value, 0x15).map(|read| read.get_command_value()),
                Some(theme.get_command_value())
            );
        }
        assert!(SoundTheme::from_u8(0x15 + 4, 0x15).is_none());
        assert!(SoundTheme::from_u8(0x14, 0x15).is_none());
    }

    #[test]
    fn intensity_out_of_range_is_refused() {
        assert!(matches!(
            Color::White.get_command_value(MAX_INTENSITY + 1),
            Err(Error::InvalidIntensity(16))
        ));
        assert_eq!(color_value(Color::White, MAX_INTENSITY), 0xaf);
    }

    #[test]
    fn speed_out_of_range_is_refused() {
        assert!(matches!(check_speed(0), Err(Error::InvalidSpeed(0))));
        assert!(matches!(
            check_speed(MAX_SPEED + 1),
            Err(Error::InvalidSpeed(8))
        ));
        assert!(matches!(check_speed(1), Ok(1)));
        assert!(matches!(check_speed(MAX_SPEED), Ok(MAX_SPEED)));
    }

    #[test]
    fn parse_frame_reads_a_command_frame() {
        let frame = command_data(&[0x01, 0x05]);
        assert_eq!(parse_frame(&frame), Some(&[0x01, 0x05][..]));
    }

    #[test]
    fn parse_frame_refuses_malformed_frames() {
        // Wrong start, wrong checksum, truncated, extra byte, empty.
        assert_eq!(parse_frame(&[0xab, 0x02, 0x01, 0x00, 0xfd]), None);
        assert_eq!(parse_frame(&[0xaa, 0x02, 0x01, 0x00, 0xfe]), None);
        assert_eq!(parse_frame(&[0xaa, 0x02, 0x01, 0x00]), None);
        assert_eq!(parse_frame(&[0xaa, 0x02, 0x01, 0x00, 0xfd, 0x00]), None);
        assert_eq!(parse_frame(&[]), None);
    }
}
