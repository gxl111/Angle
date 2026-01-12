/**
 * @file ekf_a.cpp
 * @author cqqq
 * @brief 仅使用加速度计的EKF源文件，用于旋转角度估计
 * 预测模型为角度恒定模型，即认为角度保持不变
 * 观测模型和论文中加速度计观测模型相同
 * @version 0.1
 * @date 2021-04-12
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rams/ekf_a.h"

/// 是否打印ekf过程的矩阵细节，方便调试
#define LOG_OUT 0

void EKF_A::update(Vector3d acc)
{
    /// 预测模型使用角速度不变模型
    /// angle(k+1|k) = angle(k)
    /// P(k+1|k) = P(k)+Q
    //    double  F = 1;
    double P1 = P + Q;
    //    double
    //    rotation_matrix = AngleAxisd(angle,(Vector3d()<<1,0,0).finished()).toRotationMatrix().transpose();

    /// 观测模型
    /// acc = R(angle,v)*acc(0);
    rotation_matrix = AngleAxisd(angle, r_axis).toRotationMatrix().transpose();
    acc_m = rotation_matrix * acc_init;
#if LOG_OUT
    std::cout << "rotation_matrix" << std::endl;
    std::cout << rotation_matrix << std::endl;
    std::cout << "acc_m" << std::endl;
    std::cout << acc_m << std::endl;
#endif
    /// 计算观测模型的雅可比矩阵
    double xx = r_axis[0] * r_axis[0], x = r_axis[0];
    double yy = r_axis[1] * r_axis[1], y = r_axis[1];
    double zz = r_axis[2] * r_axis[2], z = r_axis[2];
    double xy = r_axis[0] * r_axis[1];
    double xz = r_axis[0] * r_axis[2];
    double yz = r_axis[1] * r_axis[2];
    double ss = sin(angle), cc = cos(angle);
    Hx << (Matrix3d() << -ss + xx * ss, xy * ss + z * cc, xz * ss - y * cc,
           xy * ss - z * cc, -ss + yy * ss, yz * ss + cc * x,
           xz * ss + y * cc, y / z * ss - x * cc, -ss + zz * ss)
                  .finished() *
              acc_init;
    /// Hx转置
    RowVector3d Hx_t = Hx.transpose();
#if LOG_OUT
    std::cout << "Hx" << std::endl;
    std::cout << Hx << std::endl;
    std::cout << "Hx_t" << std::endl;
    std::cout << Hx_t << std::endl;
#endif
    /// 卡尔曼增益
    K = P1 * Hx_t * ((Hx * P1 * Hx_t + R).inverse());
    /// 更新
    angle = angle + K * (acc - acc_m);
    /// 更新协方差矩阵
    P = (1 - K * Hx) * P1;
#if LOG_OUT
    std::cout << "K" << std::endl;
    std::cout << K << std::endl;
    std::cout << "P" << std::endl;
    std::cout << P << std::endl;
    std::cout << "---" << std::endl;
    std::cout << "acc" << std::endl;
    std::cout << acc << std::endl;
    std::cout << "acc_m" << std::endl;
    std::cout << acc_m << std::endl;
    std::cout << acc - acc_m << std::endl;
    std::cout << "angle" << std::endl;
    std::cout << angle << std::endl;
#endif
}
