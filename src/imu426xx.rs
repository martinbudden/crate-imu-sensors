use embassy_time::Instant;

#[cfg(feature = "nalgebra")]
use nalgebra::Vector3;
#[cfg(feature = "vqm")]
use vqm::Vector3;

use super::{
    AccSensitivity, AccUnits, AxisOrder, GyroSensitivity, GyroUnits, Imu, ImuBus, ImuCommon, ImuDevice,
    ImuDeviceConfig, ImuError, Vector3Ext,
};

// ICM-42688-P I2C address
const I2C_ADDRESS: u8 = 0x68;
const I2C_ADDRESS_ALTERNATIVE: u8 = 0x69;

/// IMU Registers.
struct Reg;

impl Reg {
    const _SENSOR_CONFIG0: u8 = 0x03;

    const DEVICE_CONFIG: u8 = 0x11;
    const INT_CONFIG: u8 = 0x14;
    const _FIFO_CONFIG: u8 = 0x16;

    const _TEMP_DATA1: u8 = 0x1D;
    const _TEMP_DATA0: u8 = 0x1E;
    const ACCEL_DATA_X1: u8 = 0x1F;
    const _ACCEL_DATA_X0: u8 = 0x20;
    const _ACCEL_DATA_Y1: u8 = 0x21;
    const _ACCEL_DATA_Y0: u8 = 0x22;
    const _ACCEL_DATA_Z1: u8 = 0x23;
    const _ACCEL_DATA_Z0: u8 = 0x24;
    const GYRO_DATA_X1: u8 = 0x25;
    const _GYRO_DATA_X0: u8 = 0x26;
    const _GYRO_DATA_Y1: u8 = 0x27;
    const _GYRO_DATA_Y0: u8 = 0x28;
    const _GYRO_DATA_Z1: u8 = 0x29;
    const _GYRO_DATA_Z0: u8 = 0x2A;

    const _TMST_FSYNCH: u8 = 0x2B;
    const _TMST_FSYNCHL: u8 = 0x2C;
    const _INT_STATUS: u8 = 0x2D;

    const _FIFO_COUNTH: u8 = 0x2E;
    const _FIFO_COUNTL: u8 = 0x2F;
    const _FIFO_DATA: u8 = 0x30;

    const _APEX_DATA0: u8 = 0x31;
    const _APEX_DATA1: u8 = 0x32;
    const _APEX_DATA2: u8 = 0x33;
    const _APEX_DATA3: u8 = 0x34;
    const _APEX_DATA4: u8 = 0x35;
    const _APEX_DATA5: u8 = 0x36;

    const _INT_STATUS2: u8 = 0x37;
    const _INT_STATUS3: u8 = 0x38;

    const _SIGNAL_PATH_RESET: u8 = 0x4B;
    const INTF_CONFIG0: u8 = 0x4C;
    const INTF_CONFIG1: u8 = 0x4D;
    const _AFSR_DISABLE: u8 = 0x40;

    const PWR_MGMT0: u8 = 0x4E;

    const GYRO_CONFIG0: u8 = 0x4F;
    const ACCEL_CONFIG0: u8 = 0x50;
    const _GYRO_CONFIG1: u8 = 0x51;
    const GYRO_ACCEL_CONFIG0: u8 = 0x52;
    const _ACCEL_CONFIG1: u8 = 0x53;

    const _TMST_CONFIG: u8 = 0x54;
    const _APEX_CONFIG: u8 = 0x56;
    const _SMD_CONFIG: u8 = 0x57;
    const _FIFO_CONFIG1: u8 = 0x5F;
    const _FIFO_CONFIG2: u8 = 0x60;
    const _FIFO_CONFIG3: u8 = 0x61;
    const _FSYNC_CONFIG: u8 = 0x62;
    const INT_CONFIG0: u8 = 0x63;
    const INT_CONFIG1: u8 = 0x64;

    const INT_SOURCE0: u8 = 0x65;
    const _INT_SOURCE1: u8 = 0x66;
    const _INT_SOURCE3: u8 = 0x68;
    const _INT_SOURCE4: u8 = 0x69;

    const _FIFO_LOST_PKT0: u8 = 0x6C;
    const _FIFO_LOST_PKT1: u8 = 0x6D;
    const _SELF_TEST_CONFIG3: u8 = 0x70;

    const WHO_AM_I: u8 = 0x75;

    const BANK_SEL: u8 = 0x76;
    const _INTF_CONFIG4: u8 = 0x7A;
    const _INTF_CONFIG5: u8 = 0x7B;
    const _INTF_CONFIG6: u8 = 0x7C;

    // User Bank 1 Register Map
    const _BANK1_GYRO_CONFIG_STATIC2: u8 = 0x0B;
    const BANK1_GYRO_CONFIG_STATIC3: u8 = 0x0C;
    const BANK1_GYRO_CONFIG_STATIC4: u8 = 0x0D;
    const BANK1_GYRO_CONFIG_STATIC5: u8 = 0x0E;
    const _BANK1_GYRO_CONFIG_STATIC6: u8 = 0x0F;
    const _BANK1_GYRO_CONFIG_STATIC7: u8 = 0x10;
    const _BANK1_GYRO_CONFIG_STATIC8: u8 = 0x11;
    const _BANK1_GYRO_CONFIG_STATIC9: u8 = 0x12;
    const _BANK1_GYRO_CONFIG_STATIC10: u8 = 0x13;

    // User Bank 2 Register Map
    const _BANK2_ACCEL_CONFIG_STATIC2: u8 = 0x03;
    const _BANK2_ACCEL_CONFIG_STATIC3: u8 = 0x04;
    const _BANK2_ACCEL_CONFIG_STATIC4: u8 = 0x05;
}

// IMU register bitflags
const DEVICE_CONFIG_DEFAULT: u8 = 0b_0000_0000;
const _INT1_MODE_LATCHED: u8 = 0b_0000_0100;
const INT1_MODE_PULSED: u8 = 0b_0000_0000;
const INT1_DRIVE_CIRCUIT_PUSH_PULL: u8 = 0b_0000_0010;
const INT1_POLARITY_ACTIVE_HIGH: u8 = 0b_0000_0001;
const _SENSOR_DATA_BIG_ENDIAN: u8 = 0b_0001_0000; // default
const SENSOR_DATA_LITTLE_ENDIAN: u8 = 0b_0000_0000; // datasheet gives very little information on how this works
const _UI_SIFS_CFG_DISABLE_I2C: u8 = 0b_0000_0011;
const PWR_OFF: u8 = 0x00;
const PWR_TEMP_ENABLED: u8 = 0b_0000_0000;
const PWR_GYRO_LOW_NOISE: u8 = 0b_0000_1100;
const PWR_ACCEL_LOW_NOISE: u8 = 0b_0000_0011;
const ACCEL_FILTER_LOW_LATENCY_400: u8 = 0b_1110_0000;
const _ACCEL_FILTER_LOW_LATENCY_200: u8 = 0b_1111_0000;
const GYRO_FILTER_LOW_LATENCY_400: u8 = 0b_0000_1110;
const _GYRO_FILTER_LOW_LATENCY_200: u8 = 0b_0000_1111;
const INT_CLEAR_ON_STATUS_BIT_READ: u8 = 0b_0000_0000;
const _INT_ASYNC_RESET: u8 = 0b_0000_1000; // this bit should be set to 0 for proper INT1 and INT2 pin operation
const INT_TPULSE_DURATION_8US: u8 = 0b_0100_0000; // interrupt puls duration 8us, required for ODR >=4kHz
const INT_TDEASSERT_DISABLE: u8 = 0b_0010_0000; // required for ODR >= 4kHz
const INT1_UI_DATA_READY_ENABLED: u8 = 0b_0000_1000;

const WHO_AM_I_RESPONSE_ICM42605: u8 = 0x42;
const WHO_AM_I_RESPONSE_ICM42688P: u8 = 0x47;

#[allow(missing_docs)]
#[derive(Debug, PartialEq)]
pub struct Imu426xx<B: ImuBus> {
    bus: B,
    pub common: ImuCommon,
    pub config: ImuDeviceConfig,
}

impl<B: ImuBus> ImuDevice for Imu426xx<B> {
    async fn init(
        &mut self,
        target_output_data_rate_hz: u32,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
    ) -> Result<(u32, u32), ImuError> {
        Imu426xx::init(self, target_output_data_rate_hz, gyro_sensitivity, gyro_units, acc_sensitivity, acc_units).await
    }
}

impl<B: ImuBus> Imu for Imu426xx<B> {
    type Bus = B;

    #[inline]
    fn bus(&mut self) -> &mut Self::Bus {
        &mut self.bus
    }

    #[inline]
    fn common(&self) -> &ImuCommon {
        &self.common
    }

    #[inline]
    fn common_mut(&mut self) -> &mut ImuCommon {
        &mut self.common
    }

    #[inline]
    fn config(&self) -> &ImuDeviceConfig {
        &self.config
    }

    fn preferred_sample_rate_hz(&self) -> u32 {
        _ = self;
        8000
    }

    async fn read_acc(&mut self) -> Result<(Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 6];
        self.write_read(&[Reg::ACCEL_DATA_X1], &mut buf).await?;
        let timestamp = Instant::now();

        let acc = Vector3::<f32>::from_le_bytes_6(buf) * self.common.acc_scale - self.common.acc_offset;
        Ok((self.common.map_vector(acc), timestamp))
    }

    async fn read_gyro(&mut self) -> Result<(Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 6];
        self.write_read(&[Reg::GYRO_DATA_X1], &mut buf).await?;
        let timestamp = Instant::now();

        let gyro = Vector3::<f32>::from_le_bytes_6(buf) * self.common.gyro_scale - self.common.gyro_offset;
        Ok((self.common.map_vector(gyro), timestamp))
    }

    async fn read_acc_gyro(&mut self) -> Result<(Vector3<f32>, Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 12];
        self.write_read(&[Reg::ACCEL_DATA_X1], &mut buf).await?;
        let timestamp = Instant::now();

        let [a0, a1, a2, a3, a4, a5, g0, g1, g2, g3, g4, g5] = buf;

        let acc_buf = [a0, a1, a2, a3, a4, a5];
        let gyro_buf = [g0, g1, g2, g3, g4, g5];
        let acc = Vector3::<f32>::from_le_bytes_6(acc_buf) * self.common.acc_scale - self.common.acc_offset;
        let gyro = Vector3::<f32>::from_le_bytes_6(gyro_buf) * self.common.gyro_scale - self.common.gyro_offset;
        let (acc, gyro) = self.common.map_acc_gyro(acc, gyro);
        Ok((acc, gyro, timestamp))
    }
}

impl<B: ImuBus> Imu426xx<B> {
    const DEVICE_ID: u8 = WHO_AM_I_RESPONSE_ICM42605;

    /// Constructor.
    pub fn new(bus: B, axis_order: AxisOrder) -> Self {
        Self {
            bus,
            common: ImuCommon::new(axis_order),
            config: ImuDeviceConfig {
                gyro_id_msp: ImuDeviceConfig::MSP_GYRO_ID_ICM42688P,
                acc_id_msp: ImuDeviceConfig::MSP_ACC_ID_ICM42688P,
                axis_order,
                device_id: Self::DEVICE_ID,
                address: I2C_ADDRESS,
                flags: 0,
            },
        }
    }

    /// Set a newly constructed `Imu426xx` to use it's alternative I2C address.
    #[must_use]
    pub fn with_alternative_address(mut self) -> Self {
        self.config.address = I2C_ADDRESS_ALTERNATIVE;
        self
    }

    /// # Errors
    pub async fn write_register(&mut self, reg: u8, data: u8) -> Result<(), ImuError> {
        self.bus.write_register(self.config.address, reg, data).await
    }

    /// Initialize IMU by resetting and setting registers.
    /// Returns `(gyro_sample_rate_hz, acc_sample_rate_hz)`.
    /// # Errors
    pub async fn read_register(&mut self, reg: u8) -> Result<u8, ImuError> {
        self.bus.read_register(self.config.address, reg).await
    }

    /// Initialize IMU by resetting and setting registers.
    /// Returns `(gyro_sample_rate_hz, acc_sample_rate_hz)`.
    /// # Errors
    pub async fn init(
        &mut self,
        target_output_data_rate_hz: u32,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
    ) -> Result<(u32, u32), ImuError> {
        self.write_register(Reg::BANK_SEL, 0).await?;
        self.write_register(Reg::PWR_MGMT0, PWR_OFF).await?;
        // Gyro requires minimum of 45m to complete startup.
        ImuCommon::delay_ms(50).await;

        // default reset configuration
        self.write_register(Reg::DEVICE_CONFIG, DEVICE_CONFIG_DEFAULT).await?;
        ImuCommon::delay_ms(1).await;

        // Check WhoAmI
        let chip_id = self.read_register(Reg::WHO_AM_I).await?;
        match chip_id {
            WHO_AM_I_RESPONSE_ICM42605 => {
                self.config.device_id = WHO_AM_I_RESPONSE_ICM42605;
                self.config.gyro_id_msp = ImuDeviceConfig::MSP_GYRO_ID_ICM42605;
                self.config.acc_id_msp = ImuDeviceConfig::MSP_ACC_ID_ICM42605;
            }
            WHO_AM_I_RESPONSE_ICM42688P => {
                self.config.device_id = WHO_AM_I_RESPONSE_ICM42688P;
                self.config.gyro_id_msp = ImuDeviceConfig::MSP_GYRO_ID_ICM42688P;
                self.config.acc_id_msp = ImuDeviceConfig::MSP_ACC_ID_ICM42688P;
            }
            _ => return Err(ImuError::IncorrectWhoAmI),
        }
        ImuCommon::delay_ms(1).await;

        // set anti alias filter, see pages 28ff of TDK ICM-42688-P Datasheet
        if self.config.device_id == WHO_AM_I_RESPONSE_ICM42688P {
            const GYRO_AAF_DELT: u8 = 38;
            const GYRO_AAF_DELTSQR: u16 = 1440;
            const GYRO_AAF_BITSH: u8 = 4; // gives 3dB Bandwidth of 2029 Hz
            // use intermediate result so BANK0 is restored on error.
            let result: Result<(), ImuError> = async {
                self.write_register(Reg::BANK_SEL, 1).await?;
                self.write_register(Reg::BANK1_GYRO_CONFIG_STATIC3, GYRO_AAF_DELT).await?;
                self.write_register(Reg::BANK1_GYRO_CONFIG_STATIC4, (GYRO_AAF_DELTSQR & 0xFF) as u8).await?;
                self.write_register(
                    Reg::BANK1_GYRO_CONFIG_STATIC5,
                    (GYRO_AAF_BITSH << 4) | (GYRO_AAF_DELTSQR >> 8) as u8,
                )
                .await?;
                Ok(())
            }
            .await;
            let restore_bank_0 = self.write_register(Reg::BANK_SEL, 0).await;
            result?;
            restore_bank_0?;
        }
        self.write_register(Reg::BANK_SEL, 0).await?;

        // Reg::GYRO_CONFIG1 defaults to first order gyro ui filter, 3rd order GYRO_DEC2_M2_ORD filter, so is left unchanged
        self.write_register(Reg::GYRO_ACCEL_CONFIG0, ACCEL_FILTER_LOW_LATENCY_400 | GYRO_FILTER_LOW_LATENCY_400)
            .await?;

        // Configure interrupts
        self.write_register(
            Reg::INT_CONFIG,
            INT1_MODE_PULSED | INT1_DRIVE_CIRCUIT_PUSH_PULL | INT1_POLARITY_ACTIVE_HIGH,
        )
        .await?;
        self.write_register(Reg::INT_CONFIG0, INT_CLEAR_ON_STATUS_BIT_READ).await?;

        // set interrupt pulse duration to 8us and disable de-assert duration, both required for ODR >= 4kHz
        self.write_register(Reg::INT_CONFIG1, INT_TPULSE_DURATION_8US | INT_TDEASSERT_DISABLE).await?;
        self.write_register(Reg::INT_SOURCE0, INT1_UI_DATA_READY_ENABLED).await?;

        // Configure INTF
        // TODO: or UI_SIFS_CFG_DISABLE_I2C with if IMU426xx is SPI.
        self.write_register(Reg::INTF_CONFIG0, SENSOR_DATA_LITTLE_ENDIAN).await?;
        {
            // Disable AFSR to prevent stalls in gyro output (undocumented in datasheet)
            // Code as in Betaflight `accgyro_spi_icm426xx.c`
            const CONFIG1_DEFAULT_VALUE: u8 = 0b_1001_0001;
            const CONFIG1_AFSR_MASK: u8 = 0b_0011_1111;
            const CONFIG1_AFSR_DISABLE: u8 = 0b_0100_0000;
            //let  intFConfig1 = self.bus.read_register(Reg::INTF_CONFIG1);
            //intFConfig1 &= CONFIG1_AFSR_MASK;
            //intFConfig1 |= CONFIG1_AFSR_DISABLE;
            //self.write_register(Reg::INTF_CONFIG1, intFConfig1);
            self.write_register(Reg::INTF_CONFIG1, (CONFIG1_DEFAULT_VALUE & CONFIG1_AFSR_MASK) | CONFIG1_AFSR_DISABLE)
                .await?;
        }

        // Turn on gyro and acc on before configuring Output Data Rate(ODR) and Full Scale Rate (FSRP)
        self.write_register(Reg::PWR_MGMT0, PWR_TEMP_ENABLED | PWR_GYRO_LOW_NOISE | PWR_ACCEL_LOW_NOISE).await?;
        // Gyro requires minimum of 45m to complete startup.
        ImuCommon::delay_ms(50).await;

        let gyro_config0 = self.calculate_gyro_scale_and_odr(gyro_sensitivity, gyro_units, target_output_data_rate_hz);

        self.write_register(Reg::GYRO_CONFIG0, gyro_config0).await?;
        ImuCommon::delay_ms(1).await;

        let acc_config0 = self.calculate_acc_scale_and_odr(acc_sensitivity, acc_units, target_output_data_rate_hz);
        self.write_register(Reg::ACCEL_CONFIG0, acc_config0).await?;
        ImuCommon::delay_ms(1).await;

        // return the gyro and acc sample rates actually set
        Ok((self.common.gyro_sample_rate_hz, self.common.acc_sample_rate_hz))
    }

    /// Calculate and set `gyro_scale` and `gyro_sample_rate` given the requested gyro sensitivity, units, and ODR.
    /// Targets are rounded upwards.
    /// Values greater than the maximum supported result in setting maximum supported value.
    ///
    /// Returns the value needed to set the `GYRO_CONFIG0` register.
    pub fn calculate_gyro_scale_and_odr(
        &mut self,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        target_output_data_rate_hz: u32,
    ) -> u8 {
        const GYRO_RANGE_2000_DPS: u8 = 0b_0000_0000;
        const GYRO_RANGE_1000_DPS: u8 = 0b_0010_0000;
        const GYRO_RANGE_500_DPS: u8 = 0b_0100_0000;
        const GYRO_RANGE_250_DPS: u8 = 0b_0110_0000;
        const GYRO_RANGE_125_DPS: u8 = 0b_1000_0000;
        const GYRO_RANGE_62_P_5_DPS: u8 = 0b_1010_0000;
        const GYRO_RANGE_31_P_25_DPS: u8 = 0b_1100_0000;
        const GYRO_RANGE_15_P_625_DPS: u8 = 0b_1110_0000;

        const GYRO_ODR_32000_HZ: u8 = 0b_0000_0001;
        const GYRO_ODR_16000_HZ: u8 = 0b_0000_0010;
        const GYRO_ODR_8000_HZ: u8 = 0b_0000_0011;
        const GYRO_ODR_4000_HZ: u8 = 0b_0000_0100;
        const GYRO_ODR_2000_HZ: u8 = 0b_0000_0101;
        const GYRO_ODR_1000_HZ: u8 = 0b_0000_0110;
        const GYRO_ODR_200_HZ: u8 = 0b_0000_0111;
        const GYRO_ODR_100_HZ: u8 = 0b_0000_1000;
        const GYRO_ODR_50_HZ: u8 = 0b_0000_1001;
        const GYRO_ODR_25_HZ: u8 = 0b_0000_1010;
        // const GYRO_ODR_12_P_5_HZ: u8 = 0b_0000_1011; not supported
        const GYRO_ODR_500_HZ: u8 = 0b_0000_1111;

        // calculate the GYRO_RANGE bit values to write to the Reg::GYRO_CONFIG0 register
        let (scale_dps, gyro_register_value) = match gyro_sensitivity {
            GyroSensitivity::Scale15p625Dps => (15.625 / 32768.0, GYRO_RANGE_15_P_625_DPS),
            GyroSensitivity::Scale31p25Dps => (31.25 / 32768.0, GYRO_RANGE_31_P_25_DPS),
            GyroSensitivity::Scale62p5Dps => (62.5 / 32768.0, GYRO_RANGE_62_P_5_DPS),
            GyroSensitivity::Scale125Dps => (125.0 / 32768.0, GYRO_RANGE_125_DPS),
            GyroSensitivity::Scale250Dps => (250.0 / 32768.0, GYRO_RANGE_250_DPS),
            GyroSensitivity::Scale500Dps => (500.0 / 32768.0, GYRO_RANGE_500_DPS),
            GyroSensitivity::Scale1000Dps => (1000.0 / 32768.0, GYRO_RANGE_1000_DPS),
            _ => (2000.0 / 32768.0, GYRO_RANGE_2000_DPS),
        };
        self.common.gyro_scale = if gyro_units == GyroUnits::Dps { scale_dps } else { scale_dps.to_radians() };

        // calculate the GYRO_ODR bit values to write to the Reg::GYRO_CONFIG0 register
        let (gyro_sample_rate_hz, gyro_odr) = match target_output_data_rate_hz {
            8001..=16_000 => (16_000, GYRO_ODR_16000_HZ),
            0 | 4001..=8000 => (8000, GYRO_ODR_8000_HZ),
            2001..=4000 => (4000, GYRO_ODR_4000_HZ),
            1001..=2000 => (2000, GYRO_ODR_2000_HZ),
            501..=1000 => (1000, GYRO_ODR_1000_HZ),
            201..=500 => (500, GYRO_ODR_500_HZ),
            101..=200 => (200, GYRO_ODR_200_HZ),
            51..=100 => (100, GYRO_ODR_100_HZ),
            26..=50 => (50, GYRO_ODR_50_HZ),
            0..=25 => (25, GYRO_ODR_25_HZ),
            _ => (32_000, GYRO_ODR_32000_HZ),
        };
        self.common.gyro_sample_rate_hz = gyro_sample_rate_hz;

        gyro_register_value | gyro_odr
    }

    /// Calculate and set `acc_scale` and `acc_sample_rate` given the requested acc sensitivity, units, and ODR.
    /// Targets are rounded upwards.
    /// Values greater than the maximum supported result in setting maximum supported value.
    ///
    /// Returns the value needed to set the `ACCEL_CONFIG0` register.
    pub fn calculate_acc_scale_and_odr(
        &mut self,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
        target_output_data_rate_hz: u32,
    ) -> u8 {
        const ACCEL_RANGE_16G: u8 = 0b_0000_0000;
        const ACCEL_RANGE_8G: u8 = 0b_0010_0000;
        const ACCEL_RANGE_4G: u8 = 0b_0100_0000;
        const ACCEL_RANGE_2G: u8 = 0b_0110_0000;

        const ACCEL_ODR_32000_HZ: u8 = 0b_0000_0001;
        const ACCEL_ODR_16000_HZ: u8 = 0b_0000_0010;
        const ACCEL_ODR_8000_HZ: u8 = 0b_0000_0011;
        const ACCEL_ODR_4000_HZ: u8 = 0b_0000_0100;
        const ACCEL_ODR_2000_HZ: u8 = 0b_0000_0101;
        const ACCEL_ODR_1000_HZ: u8 = 0b_0000_0110;
        const ACCEL_ODR_200_HZ: u8 = 0b_0000_0111;
        const ACCEL_ODR_100_HZ: u8 = 0b_0000_1000;
        const ACCEL_ODR_50_HZ: u8 = 0b_0000_1001;
        const ACCEL_ODR_25_HZ: u8 = 0b_0000_1010;
        // const ACCEL_ODR_12_P_5_HZ: u8 = 0b_0000_1011; not supported
        const ACCEL_ODR_500_HZ: u8 = 0b_0000_1111;

        // calculate the ACCEL_ODR bit values to write to the Reg::ACCEL_CONFIG0 register
        let (scale, acc_register_value) = match acc_sensitivity {
            AccSensitivity::Scale2G => (2.0 / 32768.0, ACCEL_RANGE_2G),
            AccSensitivity::Scale4G => (4.0 / 32768.0, ACCEL_RANGE_4G),
            AccSensitivity::Scale8G => (8.0 / 32768.0, ACCEL_RANGE_8G),
            _ => {
                // default includes  AccFullScale::Scale16G
                (16.0 / 32768.0, ACCEL_RANGE_16G)
            }
        };
        self.common.acc_scale = if acc_units == AccUnits::G { scale } else { scale * ImuCommon::G0 };

        let (acc_sample_rate_hz, acc_odr) = match target_output_data_rate_hz {
            8001..=16_000 => (16_000, ACCEL_ODR_16000_HZ),
            0 | 4001..=8000 => (8000, ACCEL_ODR_8000_HZ),
            2001..=4000 => (4000, ACCEL_ODR_4000_HZ),
            1001..=2000 => (2000, ACCEL_ODR_2000_HZ),
            501..=1000 => (1000, ACCEL_ODR_1000_HZ),
            201..=500 => (500, ACCEL_ODR_500_HZ),
            101..=200 => (200, ACCEL_ODR_200_HZ),
            51..=100 => (100, ACCEL_ODR_100_HZ),
            26..=50 => (50, ACCEL_ODR_50_HZ),
            0..=25 => (25, ACCEL_ODR_25_HZ),
            _ => (32_000, ACCEL_ODR_32000_HZ),
        };
        self.common.acc_sample_rate_hz = acc_sample_rate_hz;

        acc_register_value | acc_odr
    }
}

#[cfg(test)]
mod tests {
    // we can do float comparisons because all floats have been converted from i16s, and so can be represented exactly.
    #![allow(clippy::float_cmp)]
    use super::*;
    use crate::{AxisOrder, MockImuBus};

    #[test]
    fn imu_init() {
        let imu_bus = MockImuBus::new().with_register(Reg::WHO_AM_I, Imu426xx::<MockImuBus>::DEVICE_ID);

        let mut imu: Imu426xx<MockImuBus> = Imu426xx::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let result =
            pollster::block_on(imu.init(8000, GyroSensitivity::Max, GyroUnits::Dps, AccSensitivity::Max, AccUnits::G));

        assert!(result.is_ok());
        if let Ok((gyro_odr, acc_odr)) = result {
            assert_eq!(8000, gyro_odr);
            assert_eq!(8000, acc_odr);

            assert_eq!(2000.0 / 32768.0, imu.common.gyro_scale);
            assert_eq!(16.0 / 32768.0, imu.common.acc_scale);
            assert_eq!(8000, imu.common.gyro_sample_rate_hz);
            assert_eq!(8000, imu.common.acc_sample_rate_hz);
        }
    }
}
