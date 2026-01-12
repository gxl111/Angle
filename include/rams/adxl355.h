/**
 * @file adxl355.h
 * @author cqqq
 * @brief adxl355 驱动
 * 使用了wiringPi库
 *
 * @todo 芯片的中断当前硬件不起作用，应排查问题
 *
 * @version 1.0
 * @date 2021-04-25
 *
 * @copyright Copyright (c) 2022
 *
 */

#ifndef ANGLE_MEASUAREMENT_ADXL355_H
#define ANGLE_MEASUAREMENT_ADXL355_H

#include <cstdint>

#include "Eigen/Core"
#include "Eigen/Dense"
#include "Eigen/Geometry"
#include <iostream>
#include "wiringPi.h"
// #include <wiringPi.h>
#include "wiringPiSPI.h"

#define SPI_Speed 5000000
#define SPI_Channel 0
#define ADXL355_CE0 10

// Addresses
#define DEVID_AD 0x00
#define DEVID_MST 0x01
#define PARTID 0x02
#define REVID 0x03
#define STATUS 0x04
#define FIFO_ENTRIES 0x05
#define TEMP2 0x06
#define TEMP1 0x07
#define XDATA3 0x08
#define XDATA2 0x09
#define XDATA1 0x0A
#define YDATA3 0x0B
#define YDATA2 0x0C
#define YDATA1 0x0D
#define ZDATA3 0x0E
#define ZDATA2 0x0F
#define ZDATA1 0x10
#define OFFSET_X_H 0x1E
#define OFFSET_X_L 0x1F
#define OFFSET_Y_H 0x20
#define OFFSET_Y_L 0x21
#define OFFSET_Z_H 0x22
#define OFFSET_Z_L 0x23
#define RANGE 0x2C
#define POWER_CTL 0x2D
#define PARTID_ADD 0x02
#define SELF_TEST 0x2E
#define A_RESET 0x2F

#define FILTER 0x28

#define PARTID_Value 0xED

// Data Range
#define RANGE_2G 0x01
#define RANGE_4G 0x02
#define RANGE_8G 0x03

// Values
#define READ_BIT 0x01
#define WRITE_BIT 0x00
#define DUMMY_BYTE 0xAA
#define MEASURE_MODE 0x06 // Only accelerometer

class ADXL355
{

public:
    ADXL355()
    {
    }
    /**
     * @brief  accel初始化
     * 包括初始化spi，使能加速度计，设置加速度计测量范围，设置加速度计读取频率
     */
    void init();
    /**
     * @brief 加速度计停止
     *
     */
    void de_init();
    /**
     * @brief 设置加速度计测量范围
     *
     * @param range 可选2，4，8，单位g
     * @return 返回设定范围对应的 LSB/g
     */
    float set_range(uint8_t range);
    /**
     * @brief 加速度计停止
     *
     */
    void stop();
    /**
     * @brief 加速度计开始
     *
     */
    void start();
    /**
     * @brief 加速度计复位
     *
     */
    void reset();
    /**
     * @brief 加速度数据读取
     *
     * @return Eigen::Vector3d 返回读取到的加速度值，单位g
     */
    Eigen::Vector3d data_scan();
    /**
     * @brief 获取加速度数据
     *
     * @return Eigen::Vector3d 返回读取到的加速度值，单位g
     */
    inline Eigen::Vector3d get_acc() { return acc; }

    /**
     * @brief 获取加速度计的测量范围
     *
     * @return 寄存器实际值
     */
    uint8_t get_range();

private:
    /**
     * @brief 设置滤波寄存器，对应设值读取频率（ODR）
     *
     * @param odr 读取频率：4000，2000，1000，500
     */
    void set_filter(int odr);
    /**
     * @brief 获取传感器id
     *
     * @return uint8_t
     */
    uint8_t get_device_id();
    uint8_t get_manufacturer_info();
    uint8_t get_part_id();

    bool spi_init();

    uint8_t spi_read_write(uint8_t tx)
    {
        uint8_t data[2] = {tx, 0xaa};
        wiringPiSPIDataRW(SPI_Channel, data, 2);
        return data[1];
    }

    uint8_t read_one_byte(uint8_t addr);
    uint32_t read_len_bytes(uint8_t addr, uint8_t len);
    void read_bytes(uint8_t addr, uint8_t len);
    void write_data(uint8_t addr, uint8_t val);
    /**
     * @brief 数据转换，将原始加速度无符号加速度数据转换为有符号数据
     *
     * @param ui32_sensor_data
     * @return uint32_t
     */
    uint32_t data_conversion(uint32_t ui32_sensor_data);

    Eigen::Vector3d acc;
    uint8_t rx_buf[11];
    double temperature;
    double adxl355Scale;
};

#endif // ANGLE_MEASUAREMENT_ADXL355_H
