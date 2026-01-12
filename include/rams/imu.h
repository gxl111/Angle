/**
 * @file imu.h
 * @author cqqq
 * @brief 旋转角度测量系统的核心功能的头文件
 * 主要包括三个类：
 * VarBuf: 计算方差
 * ZVD：静止检测
 * IMU：处理惯性器件数据，计算旋转角度
 * @note 类型名和文件名处理欠妥
 * @version 2.0
 * @date 2021-11-08
 *
 * @copyright Copyright (c) 2021
 *
 */

#ifndef IMU_H
#define IMU_H

#include <iostream>
#include <algorithm>
#include "ekf_a.h"
#include "Eigen/Core"
#include "Eigen/Dense"
#include "Eigen/Geometry"

#include <vector>
#include <fstream>
#include <string>
#include <array>
#include <deque>

/**
 * @brief 用于计算固定长度 加速度模 方差的循环队列
 *
 */

class VarBuf
{
public:
    /**
     * @brief Construct a new VarBuf object
     *
     * @param s 需要计算方差数据的长度
     */
    //初始化列表的形式
    VarBuf(int s = 10) : size(s), g_(1)
    {
        vec.resize(size, g_);
        it = vec.begin();
        sum_ = g_ * size;
        _var = 0;
        index = 0;
    }

    int get_size()
    {
        return size;
    }
    /**
     * @brief 重置储存数据的容器容量
     *
     * @param s
     */
    void resize(int s)
    {
        size = s;
        vec.resize(size, g_);
        sum_ = g_ * size;
        it = vec.begin();
    }
    /**
     * @brief 添加新的加速度的模
     *
     * @param norm 加速度的模（单位 g
     */
    void add(double norm)
    {
        //        sum_ = sum_ - *it + norm;
        /// 更新和
        sum_ = sum_ + norm - vec[index];
        /// 更新均值
        _mean = sum_ / size;
        //        *it++ = norm;
        /// 添加数据
        vec[index] = norm;
        index++;
        //        if(it == vec.end()) { it = vec.begin(); }
        ///  循环
        if (index >= size)
        {
            index = 0;
        }
    }
    /**
     * @brief 计算当前数据的方差
     *
     * @return double
     */
    double var()
    {
        _var = 0;
        std::for_each(vec.begin(), vec.end(), [&](const double d)
                      { _var += (d - _mean) * (d - _mean); });
        _var /= (size - 1);
        return _var;
    }

    double sum()
    {
        return sum_;
    }
    double mean()
    {
        return _mean;
    }

private:
    /// 长度
    int size;
    /// 加速度的模，单位为 g， 默认为1
    int g_;
    /// 当前添加数据的索引
    int index = 0;
    /// 用于储存数据的vector
    std::vector<double> vec;
    /// 迭代器，和index目的类似，暂不使用
    std::vector<double>::iterator it;
    /// 当前所存数据的方差
    double _var;
    /// 当前所存数据的和
    double sum_;
    /// 当前所存数据的均值
    double _mean;
};

/**
 * @brief 零速度检测类
 * 用于判断是否处于静止状态，再计算旋转轴过程中需要使用
 * 检测原理是判断加速度计的模和一定窗口内的方差处于一定阈值内
 */
class ZVD
{
public:
    /**
     * @brief Construct a new ZVD object
     * @todo 应该将上下界的参数放进构造函数的形参中
     * @param var_size 算方差用到的窗口大小
     */
    ZVD(int var_size = 20) : acc_norm_size(var_size), _acc_up(1.004), _acc_bottom(0.996), _acc_var_limit(0.0001)
    {
        acc_norm_var_buf = new VarBuf(acc_norm_size);//20个数据
        count = 0;
    }
    /**
     * @brief 设置计算方差用到的窗口大小
     *
     * @param var_size 算方差用到的窗口大小
     */
    void set_norm_buf_size(int var_size);
    /**
     * @brief 添加新的加速度数据，并返回当前是否静止
     *
     * @param acc 三轴加速度值，单位g
     * @return true 当前状态静止
     * @return false 当前状态非静止
     */
    bool update(Eigen::Vector3d acc);
    /**
     * @brief 设置加速度模的阈值
     *
     * @param up 上界
     * @param bottom  下界
     */
    void set_norm_threshold(double up, double bottom);
    /**
     * @brief 设置加速度模的方差的阈值
     *
     * @param up 上界（方差总大于0
     */
    void set_norm_var_limit(double up);
    /**
     * @brief 设置零速度检测器的时间阈值
     *
     * @param in 进入静止状态的连续满足条件的时间长度，单位为采样个数
     * @param out 退出静止状态的连续满足条件的时间长度，单位为采样个数
     */
    void set_duration_in_out(int in, int out);

private:
    bool is_stationary = false;
    //    bool is_stationary_lastdt = false;
    /// 加速度模的上界 单位g
    double _acc_up = 1.004; // 10.04;
    /// 加速度模的下界 单位g
    double _acc_bottom = 0.996; // 9.96;
    ///  加速度模方差的上限
    double _acc_var_limit = 0.001;
    /// 用于保存新测量的加速度的模
    double acc_norm = 1;
    /// 计算方差所需要加速度模的个数
    int acc_norm_size = 20;
    /// 进入静止状态需要连续满足条件的时间长度，单位为采样个数
    int duration_in = 10;
    /// 退出静止状态需要连续满足条件的时间长度，单位为采样个数
    int duration_out = 3;
    /// 加速度大小和方差连续满足静止条件的次数
    int count = 0;
    /// 用于计算加速度大小的方差
    VarBuf *acc_norm_var_buf;
};

struct AngleData
{
    double time;
    double angle;
};

/**
 * @brief 角度测量系统的核心代码
 * 目前只是用了加速度计
 * @todo  类名需要改一下
 */
class IMU
{
public:
    IMU();
    ~IMU();

    /// 系统状态定义
    enum STATE
    {
        /// 运动状态
        MOVING = 0,
        STATION,
        /// 旋转轴计算状态
        ROT_AXIS_NO,         // 还没
        R_AXIS_CAL_IS_START, // 准备开始
        R_AXIS_GET_ONE,      // 得到第一个静止区间
        R_AXIS_GET_TWO,      // 得到第二个静止区间
        R_AXIS_GET_THREE,    // 得到第三个静止区间
        R_AXIS_SUCCESS,      // 旋转轴计算成功
        /// 0角度位置设置状态
        Z_POINT_NOT_SET,     // 还没设置零点
        Z_POINT_SET          // 已经设置了
    };
    // enum ROT_AXIS_STATE
    // {
    //     NOTHING,
    //     CAL_IS_START,
    //     GET_ONE,
    //     GET_TWO,
    //     GET_THREE,
    //     SUCCESS
    // }

    /**
     * @brief 获取角度测量系统的状态，包括旋转轴状态和零点设置状态
     * 运动状态在添加新加速度数据的时候返回
     * @return std::vector<STATE>
     */
    std::vector<STATE> get_rams_state() { return {axis_info, zero_point_info}; }

    /**
     * @brief 添加加速度数据
     *
     * @return STATE 设备运动状态
     */
    STATE update_data(Eigen::Vector3d &); // 添加加速度数据

    /**
     * @brief 获得旋转角度
     *
     * @return double
     */
    double get_angle();

    /**
     * @brief 获取用于估计角度的旋转轴
     *
     * @return Eigen::Vector3d
     */
    Eigen::Vector3d get_rotation_axis();

    /**
     * @brief 直接指定旋转轴方向
     *
     * @param r_ax 表示旋转轴方向的3维单位向量
     */
    inline void set_rotation_axis(Eigen::Vector3d r_ax)
    {  //得到旋转轴
        rotation_axis = r_ax;
        //计算出旋转轴
        is_rotation_axis_get = true;

        is_start_cal_rot_axis = false;

        axis_info = R_AXIS_SUCCESS;
    }

    /**
     * @brief 开始计算旋转轴过程
     *
     */
    inline void start_cal_rotation_axis()
    {
        is_start_cal_rot_axis = true;
        is_rotation_axis_get = false;
        axis_info = R_AXIS_CAL_IS_START;
    }

    /**
     * @brief 清除当前旋转轴，准备重新计算
     *
     */
    inline void reset_rotation_axis()
    {
        acc_buf.clear();
        init_acc_buf.clear();
        is_rotation_axis_get = false;
    }

    /**
     * @brief 是否已经计算出旋转轴
     * 目前该功能被get_rams_state()代替
     * @return true
     * @return false
     */
    inline bool is_rotation_axis_calculated() { return is_rotation_axis_get; }

    /**
     * @brief 离线计算旋转轴的过程
     * 先存贮加速度数据，然后计算旋转轴，
     * @note 已不用
     * @return std::string 返回成功或失败的原因
     */
    std::string calculate_rotation_axis(); // 计算旋转轴

    /**
     * @brief 设定旋转起点，也就是0°位置
     *
     * @return std::string 返回成功或失败的原因
     */
    std::string set_rotation_starting_point(); // 设定旋转起点

    /**
     * @brief 是否设定旋转起点
     * 目前该功能被get_rams_state()代替
     * @return true
     * @return false
     */
    inline bool is_init_first_acc() { return is_init_acc_; }

    /**
     * @brief 清除旋转起点
     *
     */
    inline void reset_first_acc()
    {
        is_init_acc_ = false;
        zero_point_info = Z_POINT_NOT_SET;
    }

    /**
     * @brief 获得旋转起点对应的加速度值
     *
     * @return Eigen::Vector3d
     */
    inline Eigen::Vector3d get_first_acc() { return init_acc; }

    /**
     * @brief 从2进制文件中载入离线数据用于测试
     *
     * @param filename
     */
    void importAsciiData(const char *filename);

    /**
     * @brief 设置零速度检测的加速度模阈值参数
     *
     * @param up
     * @param bottom
     */
    void set_acc_norm_threshold(double up, double bottom);
    
    /**
     * @brief 设置零速度检测的加速度方差阈值参数
     *
     * @param up
     */
    void set_acc_norm_var_limit(double up);

    inline void clear_acc_buf()
    {
        acc_buf.clear();
    }

    //    inline void clear_angle_buf(){ angle_buf.clear(); }
    inline bool is_start_angle() { return start_angle; }

    //    bool is_start_measure()

private:
    /**************************************/
    /*********计算旋转轴用的变量和函数*******/
    bool is_start_cal_rot_axis = false; // 是否开始计算旋转轴/ 计算完成后变false
    /**
     * @brief 保存加速度数据去计算选中轴
     * @note 具体实现中，if (diff.norm() < M_PI / 9) 这个阈值可以调，表示两次旋转位置相差的最小角度
     * @param acc 加速度数据
     * @param s 设备运动状态
     */
    void record_data_to_cal_rot_axis(Eigen::Vector3d &acc, STATE s);
    /**
     * @brief 根据分离好的三个重力加速度值计算旋转轴
     * 在上面函数中调用
     * @return true
     * @return false
     */
    bool cal_rot_axis();
    /// 多组静止数据
    std::vector<std::vector<Eigen::Vector3d>> static_buf;
    /// 一组静止数据
    std::vector<Eigen::Vector3d> static_v;
    /// 静止数据平均值缓存
    std::array<Eigen::Vector3d, 4> acc_mean_buf;
    /**************************************/

    /// 旋转轴计算状态
    STATE axis_info = ROT_AXIS_NO;
    /// 旋转起点设置状态
    STATE zero_point_info = Z_POINT_NOT_SET;
    // std::string axis_info;

    bool is_rotation_axis_get = false; // 计算出旋转轴
    bool is_start_measure = false;
    bool is_init_acc_ = false;
    bool start_angle = false;

    double angle;
    Eigen::Vector3d rotation_axis;
    Eigen::Vector3d acc;
    Eigen::Vector3d gyro;
    EKF_A *ekf;
    ZVD *zvd;
    std::vector<Eigen::Vector3d> acc_buf;      // 用于计算旋转轴的加速度缓存，在reset_rotation_axis函数中清空
    Eigen::Vector3d init_acc;                  //
    std::vector<Eigen::Vector3d> init_acc_buf; // 用于计算起点的加速度缓存，只要静止就记录，一动就清空, 重置旋转轴时也清空
};

#endif // IMU_H
