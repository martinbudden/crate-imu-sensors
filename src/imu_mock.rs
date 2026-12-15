use embassy_time::Instant;

#[cfg(feature = "nalgebra")]
use nalgebra::Vector3;
#[cfg(feature = "vqm")]
use vqm::Vector3;

use super::{
    AccSensitivity, AccUnits, AxisOrder, GyroSensitivity, GyroUnits, Imu, ImuBus, ImuCommon, ImuDevice,
    ImuDeviceConfig, ImuError, Vector3Ext,
};

struct Reg;

impl Reg {
    const ACC_XL: u8 = 0x20;
    const _ACC_XH: u8 = 0x21;
    const _ACC_YL: u8 = 0x22;
    const _ACC_YH: u8 = 0x23;
    const _ACC_ZL: u8 = 0x24;
    const _ACC_ZH: u8 = 0x25;
    const GYRO_XL: u8 = 0x26;
    const _GYRO_XH: u8 = 0x27;
    const _GYRO_YL: u8 = 0x28;
    const _GYRO_YH: u8 = 0x29;
    const _GYRO_ZL: u8 = 0x2A;
    const _GYRO_ZH: u8 = 0x2B;
}

#[allow(missing_docs)]
#[derive(Debug, PartialEq)]
pub struct ImuMock<B: ImuBus> {
    bus: B,
    pub common: ImuCommon,
    pub config: ImuDeviceConfig,
}

impl<B: ImuBus> ImuDevice for ImuMock<B> {
    async fn init(
        &mut self,
        target_output_data_rate_hz: u32,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        acc_sensitivity: AccSensitivity,
        acc_units: AccUnits,
    ) -> Result<(u32, u32), ImuError> {
        ImuMock::init(self, target_output_data_rate_hz, gyro_sensitivity, gyro_units, acc_sensitivity, acc_units).await
    }
}

impl<B: ImuBus> Imu for ImuMock<B> {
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
        self.bus().read_registers(0, Reg::ACC_XL, &mut buf).await?;
        let timestamp = Instant::now();

        let acc = Vector3::<f32>::from_le_bytes_6(buf) * self.common.acc_scale - self.common.acc_offset;
        Ok((self.common.map_vector(acc), timestamp))
    }

    async fn read_gyro(&mut self) -> Result<(Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 6];
        self.bus().read_registers(0, Reg::GYRO_XL, &mut buf).await?;
        let timestamp = Instant::now();

        let gyro = Vector3::<f32>::from_le_bytes_6(buf) * self.common.gyro_scale - self.common.gyro_offset;
        Ok((self.common.map_vector(gyro), timestamp))
    }

    async fn read_acc_gyro(&mut self) -> Result<(Vector3<f32>, Vector3<f32>, Instant), ImuError> {
        let mut buf = [0u8; 12];
        self.bus().read_registers(0, Reg::ACC_XL, &mut buf).await?;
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

impl<B: ImuBus> ImuMock<B> {
    /// Constructor.
    pub fn new(bus: B, axis_order: AxisOrder) -> Self {
        Self {
            bus,
            common: ImuCommon::new(axis_order),
            config: ImuDeviceConfig {
                gyro_id_msp: ImuDeviceConfig::MSP_ACC_ID_DEFAULT,
                acc_id_msp: ImuDeviceConfig::MSP_ACC_ID_DEFAULT,
                axis_order,
                device_id: 0,
                address: 0,
                flags: 0,
            },
        }
    }

    pub async fn set_acc(&mut self, acc: Vector3<f32>) {
        let acc_unscaled = (acc + self.common.acc_offset) / self.common.acc_scale;
        #[cfg(feature = "nalgebra")]
        let acc_unscaled = acc_unscaled.map(|x| x.clamp(f32::from(i16::MIN), f32::from(i16::MAX)));
        #[cfg(feature = "vqm")]
        let acc_unscaled = acc_unscaled.clamp_elements(f32::from(i16::MIN), f32::from(i16::MAX));
        #[allow(clippy::cast_possible_truncation)]
        let x_i16 = acc_unscaled.x as i16;
        #[allow(clippy::cast_possible_truncation)]
        let y_i16 = acc_unscaled.y as i16;
        #[allow(clippy::cast_possible_truncation)]
        let z_i16 = acc_unscaled.z as i16;

        let x = x_i16.to_le_bytes();
        let y = y_i16.to_le_bytes();
        let z = z_i16.to_le_bytes();
        let data = [x[0], x[1], y[0], y[1], z[0], z[1]];
        _ = self.bus().write_registers(0, Reg::ACC_XL, &data).await;
    }

    pub async fn set_gyro(&mut self, gyro: Vector3<f32>) {
        let gyro_unscaled = (gyro + self.common.gyro_offset) / self.common.gyro_scale;
        #[cfg(feature = "nalgebra")]
        let gyro_unscaled = gyro_unscaled.map(|x| x.clamp(f32::from(i16::MIN), f32::from(i16::MAX)));
        #[cfg(feature = "vqm")]
        let gyro_unscaled = gyro_unscaled.clamp_elements(f32::from(i16::MIN), f32::from(i16::MAX));

        #[allow(clippy::cast_possible_truncation)]
        let x_i16 = gyro_unscaled.x as i16;
        #[allow(clippy::cast_possible_truncation)]
        let y_i16 = gyro_unscaled.y as i16;
        #[allow(clippy::cast_possible_truncation)]
        let z_i16 = gyro_unscaled.z as i16;

        let x = x_i16.to_le_bytes();
        let y = y_i16.to_le_bytes();
        let z = z_i16.to_le_bytes();
        let data = [x[0], x[1], y[0], y[1], z[0], z[1]];
        _ = self.bus().write_registers(0, Reg::GYRO_XL, &data).await;
    }

    pub fn max_preferred_sample_rate_hz(&self) -> u32 {
        _ = self;
        8000
    }

    /// Initialize IMU.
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
        self.bus.write_register(0, 0, 0).await?;

        self.calculate_acc_scale(acc_sensitivity, acc_units);

        self.calculate_gyro_scale_and_odr(gyro_sensitivity, gyro_units, target_output_data_rate_hz);

        Ok((self.common.gyro_sample_rate_hz, self.common.acc_sample_rate_hz))
    }

    pub fn calculate_gyro_scale_and_odr(
        &mut self,
        gyro_sensitivity: GyroSensitivity,
        gyro_units: GyroUnits,
        target_output_data_rate_hz: u32,
    ) {
        let scale_dps = match gyro_sensitivity {
            GyroSensitivity::Scale125Dps => 125.0,
            GyroSensitivity::Scale250Dps => 250.0,
            GyroSensitivity::Scale500Dps => 500.0,
            GyroSensitivity::Scale1000Dps => 1000.0,
            _ => 2000.0,
        };
        self.common.gyro_scale = if gyro_units == GyroUnits::Dps { scale_dps } else { scale_dps.to_radians() };

        self.common.gyro_sample_rate_hz = target_output_data_rate_hz;
    }

    pub fn calculate_acc_scale(&mut self, acc_sensitivity: AccSensitivity, acc_units: AccUnits) {
        let scale = match acc_sensitivity {
            AccSensitivity::Scale2G => 2.0 / 32768.0,
            AccSensitivity::Scale4G => 4.0 / 32768.0,
            AccSensitivity::Scale8G => 8.0 / 32768.0,
            _ => 16.0 / 32768.0,
        };
        self.common.acc_scale = if acc_units == AccUnits::G { scale } else { scale * ImuCommon::G0 };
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
        let imu_bus = MockImuBus::new();
        let mut imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let result =
            pollster::block_on(imu.init(8000, GyroSensitivity::Max, GyroUnits::Dps, AccSensitivity::Max, AccUnits::G));

        assert!(result.is_ok());
        if let Ok((gyro_register_value, acc_register_value)) = result {
            assert_eq!(8000, gyro_register_value);
            assert_eq!(1000, acc_register_value);
            //assert_eq!(2000.0 / 32768.0, state.gyro_scale);
            //assert_eq!(16.0 / 32768.0, state.acc_scale);
            //assert_eq!(6664, state.gyro_sample_rate_hz);
            //assert_eq!(6664, state.acc_sample_rate_hz);
        }
    }
    #[test]
    fn acc_buf() {
        let imu_bus = MockImuBus::new();
        let imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        // TODO: sit down and work out some useful test data for this
        let data: [u8; 6] = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
        let acc = Vector3::<f32>::from_le_bytes_6(data) * imu.common.acc_scale - imu.common.acc_offset;
        assert_eq!(Vector3::<f32>::new(0.0, 0.0, 0.0), acc);
    }
    #[test]
    fn gyro_buf() {
        let imu_bus = MockImuBus::new();
        let imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        // TODO: sit down and work out some useful test data for this
        let data: [u8; 6] = [0x10, 0x00, 0x00, 0x01, 0x00, 0x7f];
        let gyro = Vector3::<f32>::from_le_bytes_6(data) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(0.976_562_5, 15.625, 1984.375), gyro);

        let data: [u8; 6] = [0x01, 0x00, 0x80, 0x00, 0xff, 0x7f];
        let gyro = Vector3::<f32>::from_le_bytes_6(data) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(0.061_035_156, 7.8125, 1999.939), gyro);
    }
    #[test]
    fn scale_acc() {
        let imu_bus = MockImuBus::new();
        let mut imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let acc_scale = imu.acc_scale() * 32768.0;
        assert_eq!(8.0, acc_scale);

        let acc = Vector3::<f32>::new(0.5, 2.0, 1.0);
        pollster::block_on(imu.set_acc(acc));

        let mut buf = [0u8; 6];
        let _result = pollster::block_on(imu.bus().read_registers(0, Reg::ACC_XL, &mut buf));
        assert_eq!([0x00, 0x08, 0x00, 0x20, 0x00, 0x10], buf);

        let a = Vector3::<f32>::from_le_bytes_6(buf) * imu.common.acc_scale - imu.common.acc_offset;
        assert_eq!(Vector3::<f32>::new(0.5, 2.0, 1.0), a);
    }
    #[test]
    fn read_acc() {
        let imu_bus = MockImuBus::new();
        let mut imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        let acc = Vector3::<f32>::new(0.5, 2.0, 1.0);
        pollster::block_on(imu.set_acc(acc));
        let result = pollster::block_on(imu.read_acc());
        assert!(result.is_ok());
        if let Ok((acc, _timestamp)) = result {
            assert_eq!(acc, Vector3::<f32>::new(0.5, 2.0, 1.0));
        }
    }
    #[test]
    fn scale_gyro() {
        let imu_bus = MockImuBus::new();
        let mut imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);
        let gyro_scale = imu.gyro_scale() * 32768.0;
        assert_eq!(2000.0, gyro_scale);

        let mut buf = [0u8; 6];

        let gyro = Vector3::<f32>::new(125.0, 1000.0, 1750.0);
        pollster::block_on(imu.set_gyro(gyro));
        let _result = pollster::block_on(imu.bus().read_registers(0, Reg::GYRO_XL, &mut buf));
        assert_eq!([0x00, 0x08, 0x00, 0x40, 0x00, 0x70], buf);
        let g = Vector3::<f32>::from_le_bytes_6(buf) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(125.0, 1000.0, 1750.0), g);

        let gyro = Vector3::<f32>::new(500.0, 1000.0, 2000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let _result = pollster::block_on(imu.bus().read_registers(0, Reg::GYRO_XL, &mut buf));
        assert_eq!([0x00, 0x20, 0x00, 0x40, 0xFF, 0x7F], buf);
        let g = Vector3::<f32>::from_le_bytes_6(buf) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(500.0, 1000.0, 1999.939), g);

        let gyro = Vector3::<f32>::new(2000.0, 4000.0, 10_000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let _result = pollster::block_on(imu.bus().read_registers(0, Reg::GYRO_XL, &mut buf));
        assert_eq!([0xFF, 0x7F, 0xFF, 0x7F, 0xFF, 0x7F], buf);
        let g = Vector3::<f32>::from_le_bytes_6(buf) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(1999.939, 1999.939, 1999.939), g);

        let gyro = Vector3::<f32>::new(-2000.0, -4000.0, -10_000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let _result = pollster::block_on(imu.bus().read_registers(0, Reg::GYRO_XL, &mut buf));
        assert_eq!([0x00, 0x80, 0x00, 0x80, 0x00, 0x80], buf);
        let g = Vector3::<f32>::from_le_bytes_6(buf) * imu.common.gyro_scale - imu.common.gyro_offset;
        assert_eq!(Vector3::<f32>::new(-2000.0, -2000.0, -2000.0), g);
    }
    #[test]
    fn read_gyro() {
        let imu_bus = MockImuBus::new();
        let mut imu: ImuMock<MockImuBus> = ImuMock::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);
        let gyro_scale = imu.gyro_scale() * 32768.0;
        assert_eq!(2000.0, gyro_scale);

        let gyro = Vector3::<f32>::new(125.0, 1000.0, 1750.0);
        pollster::block_on(imu.set_gyro(gyro));
        let result = pollster::block_on(imu.read_gyro());
        assert!(result.is_ok());
        if let Ok((gyro, _timestamp)) = result {
            assert_eq!(gyro, Vector3::<f32>::new(125.0, 1000.0, 1750.0));
        }

        let gyro = Vector3::<f32>::new(500.0, 1000.0, 2000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let result = pollster::block_on(imu.read_gyro());
        assert!(result.is_ok());
        if let Ok((gyro, _timestamp)) = result {
            assert_eq!(gyro, Vector3::<f32>::new(500.0, 1000.0, 1999.939));
        }

        let gyro = Vector3::<f32>::new(2000.0, 4000.0, 10_000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let result = pollster::block_on(imu.read_gyro());
        assert!(result.is_ok());
        if let Ok((gyro, _timestamp)) = result {
            assert_eq!(gyro, Vector3::<f32>::new(1999.939, 1999.939, 1999.939));
        }

        let gyro = Vector3::<f32>::new(-2000.0, -4000.0, -10_000.0);
        pollster::block_on(imu.set_gyro(gyro));
        let result = pollster::block_on(imu.read_gyro());
        assert!(result.is_ok());
        if let Ok((gyro, _timestamp)) = result {
            assert_eq!(gyro, Vector3::<f32>::new(-2000.0, -2000.0, -2000.0));
        }
    }
}
