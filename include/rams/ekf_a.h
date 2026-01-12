/**
 * @file ekf_a.h
 * @author cqqq
 * @brief 仅使用加速度计的EKF头文件，用于旋转角度估计
 * 预测模型为角度恒定模型，即认为角度保持不变
 * 观测模型和论文中加速度计观测模型相同
 * @version 0.1
 * @date 2021-04-12
 *
 * @copyright Copyright (c) 2022
 *
 */

#ifndef EKF_A_H
#define EKF_A_H

#include <iostream>
#include "Eigen/Core"
#include "Eigen/Dense"
#include "Eigen/Geometry"
//#include <cmath>
using namespace Eigen;
// using namespace std;

/**
 * @brief 只使用加速度计的用于旋转角度估计的类
 * 测模型为角度恒定模型，即认为角度保持不变
 * 观测模型和论文中加速度计观测模型相同
 * 噪声矩阵数值根据实际经验值设定，没有严格遵守数据手册
 * 
 * @note 使用update之前必须判断是否init，即update之前必须调用init()
 * @todo init、constructor、reset等函数功能不够清晰，需要进一步整理
 */
class EKF_A
{
public:
    /**
     * @brief Construct a new ekf object
     * 
     * @param r_a 给定旋转轴
     * @param a 0角度时的初始加速度测量值
     * @param q 预测模型的噪声
     * @param r 观测模型的噪声矩阵
     * @param t 加速度计采样时间(该模型中无用)
     */
    EKF_A(Vector3d r_a = (Vector3d() << 1, 0, 0).finished(),
          Vector3d a = (Vector3d() << 0, 0, 1).finished(),
          double q = 0.002,
          Matrix3d r = Matrix3d::Identity() * 0.063,
          double t = 0) : r_axis(r_a), acc_init(a), sample_period(t), Q(q), R(r)
    {
        P = 1;
    }
    /**
     * @brief 初始化ekf
     * 主要目的是旋转角度归零，重置旋转轴和初始加速度值
     * 
     * @param r_a 
     * @param a 
     * @param q 
     * @param r 
     * @param t 
     * 形参和构造函数定义相同
     */
    void init(Vector3d r_a = (Vector3d() << 1, 0, 0).finished(),
              Vector3d a = (Vector3d() << 0, 0, 1).finished(),
              double q = 0.002,
              Matrix3d r = Matrix3d::Identity() * 0.0063,
              double t = 0)
    {
        r_axis = r_a;
        acc_init = a;
        Q = q;
        R = r;
        sample_period = t;
        P = 1;
        is_init_ = true;
        angle = 0;
    }
    /**
     * @brief 判断是否调用init()
     * 
     * @return true 已经调用
     * @return false 没调用
     */
    inline bool is_init() { return is_init_; }
    /**
     * @brief 重置ekf的旋转角度和状态协方差
     * 
     */
    inline void reset()
    {
        angle = 0;
        P = 1;
        is_init_ = false;
    }
    /**
     * @brief 旋转角度估计的核心，包括更新（预测）过程和观测（修正）过程
     * 
     * @param acc 新测到的重力加速度
     */
    void update(Vector3d acc);
    /**
     * @brief 以下函数 顾名思义
     */
    inline void set_sample_period(double t)
    {
        sample_period = t;
    }
    inline void set_Q(double q)
    {
        Q = q;
    }
    inline void set_R(Matrix3d r)
    {
        R = r;
    }
    inline void set_r_axis(Vector3d r)
    {
        r_axis = r;
    }
    inline void set_acc_init(Vector3d a)
    {
        acc_init = a;
    }
    inline double get_angle()
    {
        return angle;
    }
    inline void log_out()
    {
        std::cout << "angle : " << angle << std::endl;
        std::cout << "r_axis : " << r_axis << std::endl;
        std::cout << "acc_init : " << acc_init << std::endl;
        std::cout << "Q:" << Q << std::endl;
        std::cout << "K:" << K << std::endl;
        std::cout << "R:" << R << std::endl;
        std::cout << "Q:" << Q << std::endl;
        std::cout << "P:" << P << std::endl;
    }

private:
    /// 加速度计采样周期，单位 秒，（该模型中无用
    double sample_period;
    /// 估计出来旋转角度
    double angle = 0;
    /// 预测噪声矩阵， 预测模型的噪声
    double Q;
    /// 状态协方差矩阵
    double P;
    /// 用于ekf的旋转轴，需要初始化ekf时设置
    Vector3d r_axis;
    /// 观测（测量）噪声矩阵，加速度计的噪声
    Matrix3d R;
    /// 卡尔曼增益
    RowVector3d K; // 1x3
    /// 角度为0时的加速度测量值
    Vector3d acc_init;
    /// 旋转轴和旋转角度转化过来的旋转矩阵，再观测模型中使用
    Matrix3d rotation_matrix;
    /// 观测模型的雅可比
    Vector3d Hx;
    /// 加速度计实时测量值
    Vector3d acc_m;
    /// 标记是否初始化
    bool is_init_ = false;
};

#endif // EKF_A_H
