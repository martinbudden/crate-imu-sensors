use embassy_time::Instant;

#[cfg(feature = "nalgebra")]
use nalgebra::Vector3;
#[cfg(feature = "vqm")]
use vqm::Vector3;

use super::{
    AccSensitivity, AccUnits, AxisOrder, GyroSensitivity, GyroUnits, Imu, ImuBus, ImuCommon, ImuDevice,
    ImuDeviceConfig, ImuError, Vector3Ext,
};

const I2C_ADDRESS: u8 = 0x68;
const I2C_ADDRESS_ALTERNATIVE: u8 = 0x69;

/// IMU Registers.
struct Reg;

impl Reg {
    const _SAMPLE_RATE_DIVIDER: u8 = 0x19;
    const _CONFIG: u8 = 0x1A;
    const _DLPF_CFG_260_HZ: u8 = 0b_0000_0000; // FS = 8kHz only
    const _DLPF_CFG_184_HZ: u8 = 0b_0000_0001;
    const _DLPF_CFG_94_HZ: u8 = 0b_0000_0010;
    const _DLPF_CFG_44_HZ: u8 = 0b_0000_0011;
    const _DLPF_CFG_21_HZ: u8 = 0b_0000_0100;
    const _DLPF_CFG_10_HZ: u8 = 0b_0000_0101;
    const _DLPF_CFG_5_HZ: u8 = 0b_0000_0110;

    const _GYRO_CONFIG: u8 = 0x1B;

    const _ACCEL_CONFIG: u8 = 0x1C;

    const INT_PIN_CONFIG: u8 = 0x37;

    const INT_ENABLE: u8 = 0x38;

    const _INT_STATUS: u8 = 0x3A;

    const ACCEL_XOUT_H: u8 = 0x3B;
    const _ACCEL_XOUT_L: u8 = 0x3C;
    const _ACCEL_YOUT_H: u8 = 0x3D;
    const _ACCEL_YOUT_L: u8 = 0x3E;
    const _ACCEL_ZOUT_H: u8 = 0x3F;
    const _ACCEL_ZOUT_L: u8 = 0x40;

    const _TEMP_OUT_H: u8 = 0x41;
    const _TEMP_OUT_L: u8 = 0x42;

    const GYRO_XOUT_H: u8 = 0x43;
    const _GYRO_XOUT_L: u8 = 0x44;
    const _GYRO_YOUT_H: u8 = 0x45;
    const _GYRO_YOUT_L: u8 = 0x46;
    const _GYRO_ZOUT_H: u8 = 0x47;
    const _GYRO_ZOUT_L: u8 = 0x48;

    const _USER_CTRL: u8 = 0x6A;
    const _I2C_INTERFACE_DISABLED: u8 = 0b_0001_0000;

    const PWR_MGMT_1: u8 = 0x6B;

    const PWR_MGMT_2: u8 = 0x6C;

    const WHO_AM_I: u8 = 0x75;
}

// IMU register bitflags
const _INT_LEVEL_ACTIVE_LOW: u8 = 0b_1000_0000;
const INT_LEVEL_ACTIVE_HIGH: u8 = 0;
const _INT_OPEN_DRAIN: u8 = 0b_0100_0000;
const INT_PUSH_PULL: u8 = 0;
const _INT_ENABLE_LATCHED: u8 = 0b_0010_0000;
const INT_ENABLE_PULSE: u8 = 0;
const INT_CLEAR_READ_ANY: u8 = 0b_0001_0000; // cleared on any read
const _INT_CLEAR_READ_STATUS: u8 = 0; // cleared only by reading Reg::INT_STATUS
const _FSYNCH_ACTIVE_LOW: u8 = 0b_0000_1000; // interrupt on FSYNCH pin active high
const _FSYNCH_ACTIVE_HIGH: u8 = 0;
const _FSYNCH_INT_ENABLE: u8 = 0b_0000_0100; // enable interrupt on FSYNCH pin
const FSYNCH_INT_DISABLE: u8 = 0;
const DATA_READY_ENABLE: u8 = 0b_0000_0001;
const _CLKSEL_INTERNAL_8_MHZ: u8 = 0x00;
const _CLKSEL_PLL_X_AXIS_GYRO: u8 = 0x01;
const _CLKSEL_PLL_Y_AXIS_GYRO: u8 = 0x02;
const CLKSEL_PLL_Z_AXIS_GYRO: u8 = 0x03;
const _CLKSEL_EXTERNAL_32768_HZ: u8 = 0x04;
const _CLKSEL_EXTERNAL_19P2_MHZ: u8 = 0x05;

/// MPU6000 is SPI variant of MPU6050
/// MPU6000 and MPU6050 are Big Endian.
///
#[derive(Debug, PartialEq)]
pub struct Mpu6050<B: ImuBus> {
    bus: B,
    pub common: ImuCommon,
    pub config: ImuDeviceConfig,
}

impl<B: ImuBus> ImuDevice for Mpu6050<B> {
    async fn init(
        &mut self,
        target_output_data_rate_hz: u32,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
    ) -> Result<(u32, u32), ImuError> {
        Mpu6050::init(self, target_output_data_rate_hz, gyro_sensitivity, gyro_units, acc_sensitivity, acc_units).await
    }
}

impl<B: ImuBus> Imu for Mpu6050<B> {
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
        self.write_read(&[Reg::ACCEL_XOUT_H], &mut buf).await?;
        let timestamp = Instant::now();

        let acc = Vector3::<f32>::from_be_bytes_6(buf) * self.common.acc_scale - self.common.acc_offset;
        Ok((self.common.map_vector(acc), timestamp))
    }

    async fn read_gyro(&mut self) -> Result<(Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 6];
        self.write_read(&[Reg::GYRO_XOUT_H], &mut buf).await?;
        let timestamp = Instant::now();

        let gyro = Vector3::<f32>::from_be_bytes_6(buf) * self.common.gyro_scale - self.common.gyro_offset;
        Ok((self.common.map_vector(gyro), timestamp))
    }

    async fn read_acc_gyro(&mut self) -> Result<(Vector3<f32>, Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 14];
        self.write_read(&[Reg::GYRO_XOUT_H], &mut buf).await?;
        let timestamp = Instant::now();

        let [a0, a1, a2, a3, a4, a5, _t0, _t1, g0, g1, g2, g3, g4, g5] = buf;

        let acc_buf = [a0, a1, a2, a3, a4, a5];
        let gyro_buf = [g0, g1, g2, g3, g4, g5];
        let acc = Vector3::<f32>::from_be_bytes_6(acc_buf) * self.common.acc_scale - self.common.acc_offset;
        let gyro = Vector3::<f32>::from_be_bytes_6(gyro_buf) * self.common.gyro_scale - self.common.gyro_offset;
        let (acc, gyro) = self.common.map_acc_gyro(acc, gyro);
        Ok((acc, gyro, timestamp))
    }
}

impl<B: ImuBus> Mpu6050<B> {
    const DEVICE_ID: u8 = 0x68;

    /// Constructor.
    pub fn new(bus: B, axis_order: AxisOrder) -> Self {
        Self {
            bus,
            common: ImuCommon::new(axis_order),
            config: ImuDeviceConfig {
                gyro_id_msp: ImuDeviceConfig::MSP_GYRO_ID_MPU6050,
                acc_id_msp: ImuDeviceConfig::MSP_ACC_ID_MPU6050,
                axis_order,
                device_id: Self::DEVICE_ID,
                address: I2C_ADDRESS,
                flags: 0,
            },
        }
    }

    /// Set a newly constructed `Mpu6050` to use it's alternative I2C address.
    #[must_use]
    pub fn with_alternative_address(mut self) -> Self {
        self.config.address = I2C_ADDRESS_ALTERNATIVE;
        self
    }

    /// # Errors
    pub async fn write_register(&mut self, reg: u8, data: u8) -> Result<(), ImuError> {
        self.bus.write_register(self.config.address, reg, data).await
    }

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
        // clock source: PLL with Z axis gyro reference
        self.write_register(Reg::PWR_MGMT_1, CLKSEL_PLL_Z_AXIS_GYRO).await?;
        ImuCommon::delay_ms(15).await;
        self.write_register(Reg::PWR_MGMT_2, 0x00).await?;
        ImuCommon::delay_ms(15).await;

        // Check WhoAmI
        let chip_id = self.read_register(Reg::WHO_AM_I).await?;
        if chip_id != Self::DEVICE_ID {
            return Err(ImuError::IncorrectWhoAmI);
        }

        // Configure interrupts
        self.bus
            .write_register(
                self.config.address,
                Reg::INT_PIN_CONFIG,
                INT_LEVEL_ACTIVE_HIGH | INT_PUSH_PULL | INT_ENABLE_PULSE | INT_CLEAR_READ_ANY | FSYNCH_INT_DISABLE,
            )
            .await?;
        ImuCommon::delay_ms(15).await;
        self.write_register(Reg::INT_ENABLE, DATA_READY_ENABLE).await?;
        ImuCommon::delay_ms(15).await;

        // TODO: write _gyro_sample_rate_divider to appropriate register.
        let _gyro_register_value =
            self.calculate_gyro_scale_and_odr(gyro_sensitivity, gyro_units, target_output_data_rate_hz);
        //self.write_register(Reg::, gyro_register_value).await?;

        let _acc_register_value =
            self.calculate_acc_scale_and_odr(acc_sensitivity, acc_units, target_output_data_rate_hz);
        //self.write_register(Reg::, acc_register_value).await?;

        // return the gyro and acc sample rates actually set
        Ok((self.common.gyro_sample_rate_hz, self.common.acc_sample_rate_hz))
    }

    pub fn calculate_gyro_scale_and_odr(
        &mut self,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        target_output_data_rate_hz: u32,
    ) -> u8 {
        const GYRO_RANGE_250_DPS: u8 = 0b0000_0000;
        const GYRO_RANGE_500_DPS: u8 = 0b0000_1000;
        const GYRO_RANGE_1000_DPS: u8 = 0b000_10000;
        const GYRO_RANGE_2000_DPS: u8 = 0b0001_1000;

        let (scale_dps, gyro_range) = match gyro_sensitivity {
            // full scale 125 not supported so use 250 instead.
            GyroSensitivity::Scale125Dps | GyroSensitivity::Scale250Dps => (250.0 / 32768.0, GYRO_RANGE_250_DPS),
            GyroSensitivity::Scale500Dps => (500.0 / 32768.0, GYRO_RANGE_500_DPS),
            GyroSensitivity::Scale1000Dps => (1000.0 / 32768.0, GYRO_RANGE_1000_DPS),
            _ => (2000.0 / 32768.0, GYRO_RANGE_2000_DPS),
        };
        self.common.gyro_scale = if gyro_units == GyroUnits::Dps { scale_dps } else { scale_dps.to_radians() };

        let (gyro_sample_rate_hz, gyro_odr) = match target_output_data_rate_hz {
            2001..=4000 => (4000, 1), // div by 2
            1001..=2000 => (2000, 3), // div by 4
            501..=1000 => (1000, 7),  // div by 8
            251..=500 => (500, 15),
            0..=250 => (250, 31), // assuming 8000 / (31 + 1) = 250
            _ => (8000, 0),       // div by 1
        };
        self.common.gyro_sample_rate_hz = gyro_sample_rate_hz;

        gyro_range | gyro_odr
    }

    pub fn calculate_acc_scale_and_odr(
        &mut self,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
        target_output_data_rate_hz: u32,
    ) -> u8 {
        const ACCEL_RANGE_2G: u8 = 0b0000_0000;
        const ACCEL_RANGE_4G: u8 = 0b0000_1000;
        const ACCEL_RANGE_8G: u8 = 0b0001_0000;
        const ACCEL_RANGE_16G: u8 = 0b0001_1000;
        self.common.acc_sample_rate_hz = 1000;
        let (scale, acc_range) = match acc_sensitivity {
            AccSensitivity::Scale2G => (2.0 / 32768.0, ACCEL_RANGE_2G),
            AccSensitivity::Scale4G => (4.0 / 32768.0, ACCEL_RANGE_4G),
            AccSensitivity::Scale8G => (8.0 / 32768.0, ACCEL_RANGE_8G),
            _ => (16.0 / 32768.0, ACCEL_RANGE_16G),
        };
        self.common.acc_scale = if acc_units == AccUnits::G { scale } else { scale * ImuCommon::G0 };

        // TODO: acc sample rate tops out at 1000, need to check the divisors
        let (acc_sample_rate_hz, acc_odr) = match target_output_data_rate_hz {
            251..=500 => (500, 0),
            0..=250 => (250, 0),
            _ => (1000, 0),
        };
        self.common.acc_sample_rate_hz = acc_sample_rate_hz;

        acc_range | acc_odr
    }
}

/*
impl<I2C, E> ImuBus for I2cInterface<I2C>
where
    I2C: i2c::WriteRead<Error = E> + i2c::Write<Error = E>,
{
    type Error = E;

    async fn read_register(&mut self, reg: u8) -> Result<u8, ImuError> {
        let mut buf = [0u8; 1];
        self.i2c.write_read(self.address, &[reg], &mut buf).await?;
        Ok(buf[0])
    }

    async fn read_registers(&mut self, reg: u8, data: &mut [u8]) -> Result<(), ImuError> {
        self.i2c.write_read(self.address, &[reg], data).await
    }

    async fn write_register(&mut self, reg: u8, value: u8) -> Result<(), ImuError> {
        self.i2c.write(self.address, &[reg, value]).await
    }

}
*/

#[cfg(test)]
mod tests {
    // we can do float comparisons because all floats have been converted from i16s, and so can be represented exactly.
    use super::*;
    use crate::{AxisOrder, MockImuBus};

    #[test]
    fn imu_init() {
        let imu_bus = MockImuBus::new().with_register(Reg::WHO_AM_I, Mpu6050::<MockImuBus>::DEVICE_ID);

        let mut imu: Mpu6050<MockImuBus> = Mpu6050::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let result =
            pollster::block_on(imu.init(8000, GyroSensitivity::Max, GyroUnits::Dps, AccSensitivity::Max, AccUnits::G));

        assert!(result.is_ok());
        if let Ok((gyro_sample_rate_hz, acc_sample_rate_hz)) = result {
            assert_eq!(8000, gyro_sample_rate_hz);
            assert_eq!(1000, acc_sample_rate_hz);

            assert_eq!(2000.0 / 32768.0, imu.common.gyro_scale);
            assert_eq!(16.0 / 32768.0, imu.common.acc_scale);
            assert_eq!(8000, imu.common.gyro_sample_rate_hz);
            assert_eq!(1000, imu.common.acc_sample_rate_hz);
        }
    }
    #[test]
    fn map_acc() {
        let imu_bus = MockImuBus::new();
        let mut imu: Mpu6050<MockImuBus> = Mpu6050::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let _result =
            pollster::block_on(imu.init(8000, GyroSensitivity::Max, GyroUnits::Dps, AccSensitivity::Max, AccUnits::G));
    }
}
