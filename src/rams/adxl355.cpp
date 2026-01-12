/**
 * @file adxl355.cpp
 * @author cqqq
 * @brief
 * @version 1.0
 * @date 2021-04-25
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rams/adxl355.h"
bool ADXL355::spi_init()
{
    //
    if (wiringPiSetup() == -1)
    {
        std::cout << "WiringPi Error!\n";
        return false;
    }
    else
    {
        std::cout << ("WiringPi OK!\n");
    }
    if (wiringPiSPISetupMode(SPI_Channel, SPI_Speed, 0) == -1)
    {
        std::cout << "SPI Error!\n";
        return false;
    }
    pinMode(ADXL355_CE0, OUTPUT);
    std::cout << "SPI OK!\n";
    return true;
}
uint8_t ADXL355::read_one_byte(uint8_t addr)
{
    digitalWrite(ADXL355_CE0, LOW);
    uint8_t address = addr << 1 | READ_BIT;//读操作
    uint8_t rx = spi_read_write(address);
    digitalWrite(ADXL355_CE0, HIGH);
    return rx;
}
uint32_t ADXL355::read_len_bytes(uint8_t addr, uint8_t len)
{
    uint8_t t;
    uint32_t temp = 0;
    for (t = 0; t < len; t++)
    {
        temp <<= 8;
        temp += read_one_byte(addr + 1);
    }
    return temp;
}
void ADXL355::read_bytes(uint8_t addr, uint8_t len)
{
    digitalWrite(ADXL355_CE0, LOW);
    for (int i = 0; i < len && i < 11; ++i)
    {
        rx_buf[i] = spi_read_write(addr + i);
    }
    digitalWrite(ADXL355_CE0, HIGH);
}

void ADXL355::write_data(uint8_t addr, uint8_t val)
{
    digitalWrite(ADXL355_CE0, LOW);
    uint8_t address_and_write = (addr << 1 | WRITE_BIT);
    uint8_t data[2] = {address_and_write, val};
    wiringPiSPIDataRW(SPI_Channel, data, 2);
    // spi_read_write(address_and_write,val);
    // spi_read_write(val);
    digitalWrite(ADXL355_CE0, HIGH);
}

void ADXL355::init()
{
    spi_init();
    reset();
    start();
    set_range(2);
    int a = get_range();
    std::cout << "Range: " << std::hex << a << std::endl;
    set_filter(1000);//2023-10-31 2023-11-20 default   2023 -12-28
    a = read_one_byte(FILTER);
    std::cout << "Odr: " << std::hex << a << std::endl;
    a = read_one_byte(OFFSET_Z_H);
    std::cout << "OFFSET_Z_H: " << std::hex << a << std::endl;
    a = read_one_byte(OFFSET_Z_L);
    std::cout << "OFFSET_Z_L: " << std::hex << a << std::endl;

    a = read_one_byte(OFFSET_X_H);
    std::cout << "OFFSET_X_H: " << std::hex << a << std::endl;
    a = read_one_byte(OFFSET_X_L);
    std::cout << "OFFSET_X_L: " << std::hex << a << std::endl;

    a = read_one_byte(OFFSET_Y_H);
    std::cout << "OFFSET_Y_H: " << std::hex << a << std::endl;
    a = read_one_byte(OFFSET_Y_L);
    std::cout << "OFFSET_Y_L: " << std::hex << a << std::endl;
    a = read_one_byte(STATUS);
    std::cout << "STATUS: " << std::hex << a << std::endl;
}

void ADXL355::de_init()
{
    stop();
}

float ADXL355::set_range(uint8_t range)
{
    // float adxl355Scale;
    switch (range)
    {
    case 2:
        write_data(RANGE, 0x81);
        adxl355Scale = 256000.0f;
        break;
    case 4:
        write_data(RANGE, 0x82);
        adxl355Scale = 128000.0f;
        break;
    case 8:
        write_data(RANGE, 0x83);
        adxl355Scale = 64000.0f;
        break;
    default:
        write_data(RANGE, 0x81);
        adxl355Scale = 256000.0f;
        break;
    }
    return adxl355Scale;
}
void ADXL355::reset()
{
    write_data(A_RESET, 0x52);
}

void ADXL355::stop()
{
    uint8_t ui8temp;
    ui8temp = read_one_byte(POWER_CTL);
    ui8temp = ui8temp & 0x01;
    write_data(POWER_CTL, ui8temp);
}

void ADXL355::start()
{
    uint8_t ui8temp;
    ui8temp = read_one_byte(POWER_CTL);
    int a = ui8temp;//返回的是POWER_CTL寄存器的内容
    ui8temp = ui8temp & 0xfe;

    std::cout << "POWER_CTL: " << std::hex << a << std::endl;
    write_data(POWER_CTL, ui8temp);
}

void ADXL355::set_filter(int odr)
{
    switch (odr)
    {
    case 4000:
        write_data(FILTER, 0x00);
        break;
    case 2000:
        write_data(FILTER, 0x01);
        break;
    case 1000:
        write_data(FILTER, 0x02);
        break;
    case 500:
        write_data(FILTER, 0x03);
        break;
    case 250:
        write_data(FILTER, 0x04);
        break;
    case 125:
        write_data(FILTER,0x05);
        break;
    default:
        write_data(FILTER,0x0A);
    }
}

uint8_t ADXL355::get_device_id()
{
    return read_one_byte(DEVID_AD);
}

uint8_t ADXL355::get_manufacturer_info()
{
    return read_one_byte(DEVID_MST);
}

uint8_t ADXL355::get_part_id()
{
    return read_one_byte(PARTID);
}

uint8_t ADXL355::get_range()
{
    return read_one_byte(RANGE);
}
uint32_t ADXL355::data_conversion(uint32_t ui32_sensor_data)
{
    uint32_t volatile i32Conversion = 0;
    ui32_sensor_data = (ui32_sensor_data >> 4);
    ui32_sensor_data = (ui32_sensor_data & 0x000FFFFF);

    if ((ui32_sensor_data & 0x00080000) == 0x00080000)
    {
        i32Conversion = (ui32_sensor_data | 0xFFF00000);
    }
    else
    {
        i32Conversion = ui32_sensor_data;
    }
    return i32Conversion;
}

/**
 * @brief 加速度数据读取
 *
 * @return Eigen::Vector3d 返回读取到的加速度值，单位g
 */
Eigen::Vector3d ADXL355::data_scan()
{
    /* read_bytes(TEMP1,11);*/
    // std::cout<<adxl355Scale;
    for (int i = 0; i < 9; ++i)
    {
        rx_buf[i + 2] = read_one_byte(XDATA3 + i);//地址连续  24位一组
        // std::cout<<i<<":"<< std::hex<<(int)rx_buf[i+2]<<std::endl;
    }

    uint32_t ui32Sensor;
    int d;
    ui32Sensor = (uint32_t)(rx_buf[2] << 16) | (rx_buf[3] << 8) | rx_buf[4];
    d = data_conversion(ui32Sensor);
    // std::cout<<std::hex<<d<<std::endl;
    acc[0] = d / adxl355Scale;
    ui32Sensor = (uint32_t)(rx_buf[2 + 3] << 16) | (rx_buf[3 + 3] << 8) | rx_buf[4 + 3];
    d = data_conversion(ui32Sensor);
    // std::cout<<std::hex<<d<<std::endl;
    acc[1] = d / adxl355Scale;

    ui32Sensor = (uint32_t)(rx_buf[2 + 6] << 16) | (rx_buf[3 + 6] << 8) | rx_buf[4 + 6];
    d = data_conversion(ui32Sensor);
    // std::cout<<std::hex<<d<<std::endl;
    acc[2] = d / adxl355Scale;

    return acc;
}

