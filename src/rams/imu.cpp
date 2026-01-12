/**
 * @file imu.cpp
 * @author cqqq
 * @brief
 * @version 2.0
 * @date 2021-11-08
 *
 * @copyright Copyright (c) 2021
 *
 */

#include "rams/imu.h"
#include <cstdio>
#include <deque>

void ZVD::set_norm_buf_size(int var_size)
{
    acc_norm_size = var_size;
    acc_norm_var_buf->resize(acc_norm_size);
}
void ZVD::set_norm_threshold(double up, double bottom)
{
    _acc_up = up;
    _acc_bottom = bottom;
}
void ZVD::set_norm_var_limit(double up)
{
    _acc_var_limit = up;
}
void ZVD::set_duration_in_out(int in, int out)
{
    duration_in = in;
    duration_out = out;
}
bool ZVD::update(Eigen::Vector3d acc)
{

    acc_norm = acc.norm();
    acc_norm_var_buf->add(acc_norm);
    double acc_norm_var = acc_norm_var_buf->var();

    if (is_stationary == false)
    {
        if (acc_norm <= _acc_up && acc_norm >= _acc_bottom && acc_norm_var < _acc_var_limit)
        {

            // 满足条件
            if (++count >= duration_in)
            {
                // 正式进入静止
                is_stationary = true;
                count = duration_out;
            }
        }
        else
        {
            // 不满足条件 清空
            count = 0;
        }
    }
    else
    {
        // 正式进入
        if (acc_norm > _acc_up || acc_norm < _acc_bottom || acc_norm_var >= _acc_var_limit)
        {
            // 动了
            if (--count == 0)
            {
                is_stationary = false;
            }
            else
            {
            }
        }
        else
        {
            // 没有连续动
            count = duration_out;
        }
    }
    return is_stationary;
}

/// 最小二乘拟合旋转轴，需要ceres，现在不用
// struct RotationAxisError
// {
//     RotationAxisError( const Eigen::Vector3d &a) :
//         acc_(a){}

//     template <typename T>
//     bool operator() ( const T* const params, T* residuals ) const
//     {
//         Eigen::Matrix< T, 3 , 1> v;
//         for(int i = 0; i<3;++i){
//             v[i] = acc_[i] - params[i];
//         }
//         // 园和半径
//         residuals[0] = v.norm()-params[3];
//         return true;
//     }

//     static ceres::CostFunction* Create ( const Eigen::Vector3d &a )
//     {
//         return ( new ceres::AutoDiffCostFunction< RotationAxisError, 1, 4 > (
//                      new RotationAxisError(a) ) );
//     }

//     Eigen::Vector3d acc_;
// };

IMU::IMU()
{
    zvd = new ZVD(10);
    ekf = new EKF_A();

    ekf->init();
    rotation_axis[0] = 1;
    rotation_axis[1] = 0;
    rotation_axis[2] = 0;
    //    acc_norm_var_buf.resize(acc_norm_size);
}
IMU::~IMU()
{
    delete zvd;
    delete ekf;
}

/**
 * @brief 设置零速度检测的加速度模阈值参数
 *
 * @param up
 * @param bottom
 */
void IMU::set_acc_norm_threshold(double up, double bottom)
{
    zvd->set_norm_threshold(up, bottom);
}
void IMU::set_acc_norm_var_limit(double up)
{
    zvd->set_norm_var_limit(up);
}

Eigen::Vector3d IMU::get_rotation_axis()
{
    //    if(is_rotation_axis_get){
    //        return rotation_axis;
    //    }else{
    //        Vector3d a(1,0,0);
    //        return a;
    //    }
    return rotation_axis;
}
std::string IMU::calculate_rotation_axis()
{
    std::string res = "fail";
    ZVD zvd_tmp(10);
    std::vector<std::deque<Eigen::Vector3d>> static_buf;
    std::deque<Eigen::Vector3d> static_v;
    bool flag = false;

    for (auto &a : acc_buf)
    {
        if (zvd_tmp.update(a))
        {
            flag = true;
            // 进入开始存
            static_v.push_back(a);
            while (static_v.size() > 200)
            {
                static_v.pop_front();
            }
            // if
        }
        else
        {
            if (flag == true)
            {
                // 从静态退出
                if (static_v.size() > 150)
                {
                    static_buf.push_back(static_v);
                }
                // 数量不够，
                static_v.clear();
                flag = false;
            }
        }
    }
    if (static_buf.size() > 3)
    {
        // 叉乘计算旋转轴
        std::vector<Eigen::Vector3d> acc_mean_buf; // 静止平均缓存
        for (int i = 0; i < static_buf.size(); i++)
        {
            auto a_size = static_buf[i].size();
            if (a_size >= 150)
            {
                Eigen::Vector3d _sum{0, 0, 0};
                for (auto it = static_buf[i].begin() + 25; it < static_buf[i].end() - 25; ++it)
                {
                    _sum += *it;
                }
                // for (auto &a : static_buf[i])
                // {
                //     _sum += a;
                // }
                acc_mean_buf.push_back(_sum / a_size);
            }
        }

        std::vector<Eigen::Vector3d> acc_mean_buf_next;

        acc_mean_buf_next.push_back(acc_mean_buf[0]);

        for (int i = 1; i < acc_mean_buf.size(); i++)
        {
            Eigen::Vector3d diff = acc_mean_buf[i] - acc_mean_buf[i - 1];
            if (diff.norm() > M_PI / 9)
            {
                // 夹角大于 30°
                acc_mean_buf_next.push_back(acc_mean_buf[i]);
            }
            if (acc_mean_buf_next.size() >= 3)
                break; // 跳出去在外面计算
        }
        Eigen::Vector3d rotation_axis_first;
        if (acc_mean_buf_next.size() >= 3)
        {
            // 有三个
            Eigen::Vector3d first = acc_mean_buf_next[1] - acc_mean_buf_next[0];
            Eigen::Vector3d second = acc_mean_buf_next[2] - acc_mean_buf_next[1];
            rotation_axis_first = first.cross(second);
            if (rotation_axis_first.x() < 0)
            {
                rotation_axis_first = -rotation_axis_first;
            }
            rotation_axis = rotation_axis_first / rotation_axis_first.norm();
            is_rotation_axis_get = true;
            res = "Success!!";
        }
        else
        {
            // 没有三个
            res = "失败，旋转间隔角度太小或少于三次！";
            acc_buf.clear();
        }
    }
    else
    {
        is_rotation_axis_get = false;

        res = "失败，静止区间太少！";
    }

    return res;
}

/**
 * @brief 设定旋转起点，也就是0°位置
 *
 * @return std::string 返回成功或失败的原因
 */
std::string IMU::set_rotation_starting_point()
{
    std::string res;
    if (init_acc_buf.size() < 100)
    {
        res = "数据太少,请保持静止1秒钟！";
        is_init_acc_ = false;
        zero_point_info = Z_POINT_NOT_SET;
    }
    else
    {
        Eigen::Vector3d sum(0, 0, 0);
        for_each(init_acc_buf.begin(), init_acc_buf.end(), [&](const Eigen::Vector3d &a)
                 { sum += a; });
        init_acc = sum / sum.norm();
        res = "旋转起始点设定完成！";
        is_init_acc_ = true;
        ekf->reset();
        zero_point_info = Z_POINT_SET;
    }
    return res;
}

/**
 * @brief 添加加速度数据
 *
 * @return STATE 设备运动状态
 */
IMU::STATE IMU::update_data(Eigen::Vector3d &a)
{
    acc = a;

    IMU::STATE sta;
    bool is_static = zvd->update(acc);
    sta = is_static ? STATION : MOVING;

    if (is_rotation_axis_get == false)
    {
        /// 还没旋转轴
        // acc_buf.push_back(acc); // 计算旋转轴缓存
        if (is_start_cal_rot_axis)
        {
            /// 保存数据用来计算旋转轴
            record_data_to_cal_rot_axis(acc, sta);
        }
    }
    else
    {
        /// 已有旋转轴
        if (is_static == false)
        {
            // 不静止就清零
            init_acc_buf.clear();
        }
        else
        {
            // 静止的时候存数据
            if (init_acc_buf.size() < 3000)
            {
                // 记录数据不要太多
                init_acc_buf.push_back(acc);
            }
            else
            {
                init_acc_buf.erase(init_acc_buf.begin(), init_acc_buf.begin() + 1000);
            }
        }
        if (is_init_first_acc() == false)
        {
            // 初始化起始点的函数 为set_rotation_starting_point()
            // 由外部调用
        }
        else
        {
            if (!ekf->is_init())
            {
                // 初始化ekf
                ekf->init(rotation_axis, init_acc, 0.0002, Matrix3d::Identity() * 0.0063);
            }
            else
            {
                if (is_static)
                {
                    // 静止 保持kf更新
                }
                else
                {
                    // 动 不更新
                }
                ekf->update(acc);
                angle = ekf->get_angle() / M_PI * 180;
            }
        }
    }

    return sta;
}

double IMU::get_angle()
{
    return angle;
}

void IMU::importAsciiData(const char *filename)
{
    acc_buf.clear();
    init_acc_buf.clear();
    std::string line;
    std::ifstream infile;
    double ts, d[3];
    infile.open(filename);
    if (infile.is_open())
    {
        char format[266];
        //        switch ( type )
        //        {
        //        case DATASET_COMMA_SEPARATED:
        //            sprintf ( format,"%%lf, %%lf, %%lf, %%lf" );
        //            break;
        //        case DATASET_SPACE_SEPARATED:
        //        default:
        sprintf(format, "%%lf %%lf %%lf %%lf");
        //            break;
        //        }

        int l = 0;
        while (getline(infile, line))
        {
            int res = sscanf(line.data(), format, &ts, &d[0], &d[1], &d[2]);
            if (res != 4)
            {
                std::cout << "importAsciiData(): error importing data in line " << l << ", exit" << std::endl;
            }
            else
            {
                //                ts /= unit;
                //                Eigen::Vector3d
                //                acc_buf.push_back ((Eigen::Vector3d ()<<d[0],d[1],d[2]).finished());
                update_data((Eigen::Vector3d() << d[0], d[1], d[2]).finished());
            }

            l++;
        }
        infile.close();
    }
    std::cout << "sdfasd" << acc_buf.size() << std::endl;
}

void IMU::record_data_to_cal_rot_axis(Eigen::Vector3d &acc, STATE s)
{
    std::string res = "fail";
    static bool flag = false;

    if (s == STATION)
    {
        flag = true;
        // 进入开始存
        static_v.push_back(acc);
        if (static_v.size() > 200)
        {
            static_v.erase(static_v.begin(), static_v.begin() + 10);
            static_v.erase(static_v.end() - 10, static_v.end());
            static_buf.push_back(static_v);
            static_v.clear();
        }
    }
    else
    {
        if (flag == true)
        {
            // 从静态退出
            if (static_v.size() > 150)
            {
                static_buf.push_back(static_v);
            }
            // 数量不够，
            static_v.clear();
            flag = false;
        }
    }
    Eigen::Vector3d _sum{0, 0, 0};
    int a_size;
    Eigen::Vector3d diff;
    int buf_size = static_buf.size();
    int buf_index = buf_size - 1;
    switch (buf_size)
    {
    case 0:
        /* code */
        break;
    case 1:
        /* code */
        a_size = static_buf[buf_index].size();
        for (auto &a : static_buf[buf_index])
        {
            _sum += a;
        }
        acc_mean_buf[buf_index] = (_sum / a_size);
        axis_info = R_AXIS_GET_ONE;
        break;
    case 2:
        /* code */
        a_size = static_buf[buf_index].size();
        for (auto &a : static_buf[buf_index])
        {
            _sum += a;
        }
        acc_mean_buf[buf_index] = (_sum / a_size);
        diff = acc_mean_buf[buf_index] - acc_mean_buf[buf_index - 1];
        if (diff.norm() < M_PI / 9) // 夹角小于 20° , 不能成
        {
            if (static_buf[buf_index].size() > static_buf[buf_index - 1].size())
            {
                static_buf.erase(static_buf.end() - 2);
                acc_mean_buf[buf_index - 1] = acc_mean_buf[buf_index];
                acc_mean_buf[buf_index] = Eigen::Vector3d{0, 0, 0};
            }
            else
            {
                static_buf.erase(static_buf.end() - 1);
                acc_mean_buf[buf_index] = Eigen::Vector3d{0, 0, 0};
            }
            axis_info = R_AXIS_GET_ONE;
        }
        axis_info = R_AXIS_GET_TWO;
        break;
    case 3:
        /* code */
        a_size = static_buf[buf_index].size();
        for (auto &a : static_buf[buf_index])
        {
            _sum += a;
        }
        acc_mean_buf[buf_index] = (_sum / a_size);
        diff = acc_mean_buf[buf_index] - acc_mean_buf[buf_index - 1];
        if (diff.norm() < M_PI / 9) // 夹角小于 20° , 不能成
        {
            if (static_buf[buf_index].size() > static_buf[buf_index - 1].size())
            {
                static_buf.erase(static_buf.end() - 2);
                acc_mean_buf[buf_index - 1] = acc_mean_buf[buf_index];
                acc_mean_buf[buf_index] = Eigen::Vector3d{0, 0, 0};
            }
            else
            {
                static_buf.erase(static_buf.end() - 1);
                acc_mean_buf[buf_index] = Eigen::Vector3d{0, 0, 0};
            }
            axis_info = R_AXIS_GET_TWO;
        }
        else
        {
            axis_info = R_AXIS_GET_THREE;
            if (!cal_rot_axis())
            {
                axis_info = R_AXIS_CAL_IS_START;
            }
            else
            {
                reset_first_acc();
            }
            static_buf.clear();
        }

        break;
    case 4:
        // a_size = static_buf[3].size();
        // for (auto &a : static_buf[3])
        // {
        //     _sum += a;
        // }
        // acc_mean_buf[3] = (_sum / a_size);
        break;
    default:
        break;
    }
}
bool IMU::cal_rot_axis()
{
    Eigen::Vector3d first = acc_mean_buf[1] - acc_mean_buf[0];
    Eigen::Vector3d second = acc_mean_buf[2] - acc_mean_buf[1];
    Eigen::Vector3d rotation_axis_first;
    rotation_axis_first = first.cross(second);
    if (rotation_axis_first.x() < 0)
    {
        rotation_axis_first = -rotation_axis_first;
    }
    rotation_axis = rotation_axis_first / rotation_axis_first.norm();

    is_rotation_axis_get = true;
    is_start_cal_rot_axis = false;

    axis_info = R_AXIS_SUCCESS;

    return is_rotation_axis_get;
}
