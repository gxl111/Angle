/**
 * @file main.cpp
 * @author cqqq
 * @brief 测量系统功能具体实现
 * 包括接收命令的处理
 * 测量方式的选择
 * 标定系数储存和发送
 * 旋转轴的保存和载入
 *
 * 角度模块是04类型设备 
 * 本代码使用udp通信 
 * 适配王哥数字孪生平台
 * @version 2.0
 * @date 2024-04-27
 *
 * @copyright Copyright (c) 2022
 *
 */
#include <iostream>
#include <thread>
#include <unistd.h>
#include <csignal>
#include "rams/imu.h"
#include "rams/adxl355.h"
#include "fstream"
#include <stdio.h>

#include "mavkit/MavlinkUDP.h"
#include "msg/rams_msg/mavlink.h"
#include <mutex>
#include <atomic>
#include <deque>
#include "json.hpp"
#include <sys/time.h>

/// 打印debug数据
#define DG 0

using json = nlohmann::json;
using namespace std;

/**
 * @brief 退出信号Handler
 * 程序退出的时候关闭tcp等
 * @param signum
 */
void signalHandler(int signum);
/**
 * @brief 保存加速度计标定数据
 * 保存由上位机发送下来的标定数据到"acc.calib"文件  ？为甚是上位机
 * @param msg mavlink_acc_calib_t
 */

void save_acc_cali(mavlink_message_t &msg);
/**
 * @brief 发送加速度计标定数据
 * 使用mavlink给上位机发送加速度计标定数据   mavlink非常轻量级的消息协议
 * @param msg mavlink_acc_calib_t
 */
void tx_cali_data(mavlink_message_t &msg);
/**
 * @brief 载入本地加速度计标定
 * 打开的文件名为"acc.calib"
 */
void get_cali_data();
/**
 * @brief 将旋转轴保存到配置文件
 * 配置文件为 "rams_config.json"
 * @param r_ax 旋转轴
 */
void save_rot_axis(Eigen::Vector3d r_ax);
/**
 * @brief Get the rot axis from file
 * 配置文件为 "rams_config.json"
 * @param r_ax 旋转轴
 */
void get_rot_axis_from_file(Eigen::Vector3d &r_ax);
/**
 * @brief 将指定信息写入配置文件
 * 配置文件为 "rams_config.json"
 * @param j 配置信息
 */
void write_config_json(json &j);
/**
 * @brief 将默认信息写入配置文件
 * 配置文件为 "rams_config.json"
 */
void write_config_json();
/**
 * @brief 载入配置文件
 * 包括旋转轴、测量模式、是否发送模式
 * @param r_ax 保存旋转轴的地方
 * @return json 文件中的json数据
 */
json load_config(Eigen::Vector3d &r_ax);

//生成标准消息模板
std::string generate_send_msg(const std::string& cmd_code, bool is_high_precision);
std::string generate_msg(const std::string& cmd);
//udp
MavlinkUDP *master1=nullptr;

/// RAMS核心
IMU *imu = nullptr; //这应该是一个类

/// 加速度计
ADXL355 adx;
/// 加速度计标定数据
Vector3d bias;		// 偏置
Matrix3d scale_mat; // 缩放因子
Matrix3d mis_mat;	// 错位矩阵

/// 一系列标志位，原子类型
std::atomic_bool is_tx(false);			   // 是否发送测量结果
std::atomic_bool is_send_cali(false);	   // 是否发送标定数据
std::atomic_bool is_send_rot_axis(false);  // 是否发送旋转轴
std::atomic_bool is_cal_rot_axis(false);   // 是否开始计算旋转轴
std::atomic_bool is_save_rot_axis(false);  //是否保存旋转轴
std::atomic_bool is_set_zero_point(false); // 是否设置旋转起点
std::atomic_bool is_tx_mavlink(false);	   // 是否使用mavlink 否表示使用json
std::atomic_bool is_measure_rams(false);   // 测量模式，表示是否使用高精度模式
std::atomic_bool is_tx_device_info(false); // 是否发送设备信息
std::atomic_bool is_first_stop(false); //2023-11-28
std::atomic_int  send_pre_string; //2023-11-28
int send_only_reply=1;//2023-12-3

//命令模板
const static std::string CMD_01 = generate_msg("01");
const static std::string CMD_02 = generate_msg("02");
const static std::string CMD_03 = generate_msg("03");
const static std::string CMD_04 = generate_msg("04");
const static std::string CMD_05 = generate_msg("05");
const static std::string CMD_06 = generate_msg("06");
const static std::string CMD_07 = generate_msg("07");

/// 简单的滑动窗口均值滤波容器  模板
std::deque<double> angle_mean_filter;

enum{
	GET_DEVICE=20,
	CHANGE_MODE,
	SET_ZERO,
	GET_ROT,
	CAL_ROT
};


/*--------------------设备配置---------------------------------------------*/

/// 默认设备id
static int ID = 4;
std::string localIP="192.168.0.44";
std::string serverIP="192.168.0.102";
int localPort=12347;
int serverPort=12346;//设备往这个端口发送
int sendPeriod=200000;//200ms 就是1秒发5个数据

/*--------------------设备配置---------------------------------------------*/


/// 表示状态数组的下标
enum
{
	AXIS_INFO = 0, // 旋转轴的状态
	ZERO_INFO	   // 旋转起始点设置状态
};

int main(int, char **)
{
	/// 程序终止(interrupt)信号, 在用户键入INTR字符(通常是Ctrl+C)时发出，用于通知前台进程组终止进程。
	signal(SIGINT, signalHandler);

	/*Start ADXL355*/
	adx.init();
	delay(100);
	adx.data_scan();//加速度计数据读取
	Vector3d acc = adx.get_acc(); //返回读取到的加速度值
#if DG
	std::cout << acc << "\n";//如果被定义了则输出acc
#endif
	master1=new MavlinkUDP(localIP,localPort,serverIP,serverPort,ID);//client
	master1->start();

	/*Start RAMS 算法*/
	imu = new IMU();
	/*设定RAMS算法阈值*/
	imu->set_acc_norm_threshold(1.004, 0.996);
	std::vector<IMU::STATE> imu_info = imu->get_rams_state();
	/*获取校准数据*/
	get_cali_data();

	std::cout << imu_info[AXIS_INFO] << "------" << imu_info[ZERO_INFO] << std::endl;

	Eigen::Vector3d rot_axis;	// 旋转轴
	Eigen::Vector3d zero_point; // 旋转起始点的加速度测量值
	string axis_info;			// 用于显示旋转轴状态
	string zero_info;			// 用于显示起始点设置状态

	//*************//
	// 载入旋转轴和其他设置
	load_config(rot_axis);
	// 设置旋转轴
	imu->set_rotation_axis(rot_axis);
	//*************//
	Eigen::Vector3d acc_affter_calib;

	IMU::STATE sta;			  // 判断是不是静止
	IMU::STATE last_rot_axis; // 上一个旋转轴状态， 是不是更新了

	///没什么具体含义，看看当前线程id
	std::thread::id id = std::this_thread::get_id();
	std::cout << std::hash<std::thread::id>()(id) << std::endl;
	std::cout << "cout -main- id : " << id << std::endl;

	/// 用于计算延时时间
	unsigned int run_time_us;

	while (1)
	{
		/// 获取当前时间
		run_time_us = micros(); // 返回32位无符号整数，表示自执行wiringPiSetup后所经历的微秒数(us)，最大值为71分钟，溢出复位。

		adx.data_scan();//加速度计读取数据
		Vector3d raw_data = adx.get_acc();
		//std::cout << "Acc: " << acc[0] << ", " << acc[1] << ", " << acc[2] << std::endl;//no output
                //sleep(1);
            
		if (is_send_cali)
		{
			/// 给上位机发送加速度计标定数据
			/// 只需要发送一次
			is_send_cali = false;
			/// 该功能只能通过mavlink发送
			mavlink_message_t msg;
			tx_cali_data(msg);
			//master->send_message(msg);//也是利用套接字也用到了ma
			master1->send_message(msg);//udp 
		}

		if (is_cal_rot_axis)
		{
			/// 开始计算旋转轴
			is_cal_rot_axis = false;
			//2023-11-28
			master1->send_string(generate_send_msg("03", true));
			imu->start_cal_rotation_axis();
		}

		if (is_set_zero_point)
		{
			/// 开始设置旋转起点
			is_set_zero_point = false;
			is_tx_device_info = true;
			imu->set_rotation_starting_point();
		}

		/// 将加速度计数据校准
		acc_affter_calib = scale_mat * (raw_data - bias);

		sta = imu->update_data(acc_affter_calib);
		/// 获取旋转轴和旋转起点的状态
		imu_info = imu->get_rams_state();
		// std::cout<<raw_data<<std::endl;

		switch (sta)
		{
		case IMU::STATE::STATION:
			// printf("STATION\n");
			break;
		case IMU::STATE::MOVING:
			// printf("MOVING\n");
			break;
		}

		/// 旋转轴状态处理
		switch (imu_info[AXIS_INFO])
		{
		case IMU::STATE::ROT_AXIS_NO:
			/* code */
			axis_info = "ROT_AXIS_NO";
#if DG
			printf("ROT_AXIS_NO\n");
#endif
			break;
		case IMU::STATE::R_AXIS_CAL_IS_START:
			/* code */
			axis_info = "R_AXIS_CAL_IS_START";
#if DG
			printf("R_AXIS_CAL_IS_START\n");
#endif
			break;
		case IMU::STATE::R_AXIS_GET_ONE:
			/* code */
			axis_info = "R_AXIS_GET_ONE";
#if DG
			printf("R_AXIS_GET_ONE\n");
#endif
			break;
		case IMU::STATE::R_AXIS_GET_TWO:
			/* code */
			axis_info = "R_AXIS_GET_TWO";
#if DG
			printf("R_AXIS_GET_TWO\n");
#endif
			break;
		case IMU::STATE::R_AXIS_GET_THREE:
			/* code */
			axis_info = "R_AXIS_GET_THREE";
#if DG
			printf("R_AXIS_GET_THREE\n");
#endif
			break;
		case IMU::STATE::R_AXIS_SUCCESS:
			/* 旋转轴计算成功 */
			axis_info = "R_AXIS_SUCCESS";
			rot_axis = imu->get_rotation_axis();
			if (is_send_rot_axis)
			{
				/// 使用json发送给用户计算到的旋转轴
				is_send_rot_axis = false;
				json j;
				j["ID"] = ID;
				j["run time"] = millis() * 1.0 / 1000;
				j["rotation axis"]["x"] = rot_axis.x();
				j["rotation axis"]["y"] = rot_axis.y();
				j["rotation axis"]["z"] = rot_axis.z();
				std::string str = j.dump(4);//参数4表示缩进字符串的空格数
				
				master1->send_string(generate_send_msg("06", true));
				master1->send_string(str);
				
			}
			if (is_save_rot_axis)
			{
				/// 将当前旋转轴保存
				is_save_rot_axis = false;
				save_rot_axis(rot_axis);
			}
#if DG
			std::cout << rot_axis << std::endl;
			printf("R_AXIS_SUCCESS\n");
#endif
			break;
		default:
			break;
		}

		if (last_rot_axis != imu_info[AXIS_INFO])
		{
			/// 旋转轴状态更新，则通过json数据发送出去
			json j;
			j["ID"] = ID;
			j["rotation axis info"] = axis_info;
			string s = j.dump(4);
			//master->send_string(s);
			master1->send_string(s);
			if (axis_info == "R_AXIS_SUCCESS") ///如果计算旋转轴成功，则发送一次完整的设备信息
				is_tx_device_info = true;
		}
		last_rot_axis = imu_info[AXIS_INFO]; // 更新旋转轴状态

		/// 旋转起点状态设定处理
		switch (imu_info[ZERO_INFO])
		{
		case IMU::STATE::Z_POINT_SET:
			/* code */
			zero_info = "Z_POINT_SET";
			zero_point = imu->get_first_acc();
#if DG
			std::cout << zero_point << std::endl;
			printf("Z_POINT_SET\n");
#endif
			break;
		case IMU::STATE::Z_POINT_NOT_SET:
			/* code */
			zero_info = "Z_POINT_NOT_SET";
#if DG
			printf("Z_POINT_NOT_SET\n");
#endif
			break;
		default:
			break;
		} // 旋转起点状态设定处理结束

		if (is_tx_device_info)
		{
			/// 发送设备信息
			is_tx_device_info = false;

			json j;
			j["ID"] = ID;
			j["run time"] = millis() * 1.0 / 1000;
			j["measurement mode"] = is_measure_rams ? "RAMS" : "Tilt";
			j["msg mode"] = is_tx_mavlink ? "mavlink" : "json";
			j["is moving"] = (sta == IMU::STATE::MOVING) ? "Yes" : "No";
			if (zero_info == "Z_POINT_NOT_SET")
			{
				j["zero position"] = "NULL";
			}
			else
			{
				j["zero position"]["x"] = zero_point.x();
				j["zero position"]["y"] = zero_point.y();
				j["zero position"]["z"] = zero_point.z();
			}
			if (axis_info == "R_AXIS_SUCCESS")
			{
				j["rotation axis"]["x"] = rot_axis.x();
				j["rotation axis"]["y"] = rot_axis.y();
				j["rotation axis"]["z"] = rot_axis.z();
			}
			else
			{
				j["rotation axis"] = "NULL";
			}

			string s = j.dump(4);
			//2023-11-28
			std::string msg;
			switch(send_pre_string){
				case GET_DEVICE:
					msg=generate_send_msg("03", is_measure_rams);
					break;
				case CHANGE_MODE:
					msg=generate_send_msg("04", is_measure_rams);
					break;
				case SET_ZERO:
					msg=generate_send_msg("05", is_measure_rams);
					break;
				
			}	
			master1->send_string(msg);
			master1->send_string(s);
		} /// 发送设备信息结束

		if (is_tx)
		{    
			/// 发送测量结果---no
			is_first_stop=true;
			if (is_tx_mavlink)
			{
				/// mavlink发送（原始模式，只发原始数据，其他上位机处理
				mavlink_message_t msg;
				unsigned int t = millis();
				double a[3];
				a[0] = raw_data[0];
				a[1] = raw_data[1];
				a[2] = raw_data[2];
				mavlink_msg_acc_data_pack(1, 2, &msg, t / 1000.0, a);
				//master->send_message(msg);
				master1->send_message(msg);
			}
			else
			{
				/// json发送测量结果
				double angle;
				string err;
				if (is_measure_rams)
				{
					/// RAMS高精度测量模式
					double tmp = imu->get_angle();
					/// 滑动窗均值滤波
					angle_mean_filter.push_back(tmp);
					while (angle_mean_filter.size() > 50)
					{
						angle_mean_filter.pop_front();
					}
					double sum = 0;
					for_each(angle_mean_filter.begin(), angle_mean_filter.end(),
							 [&](double ag)
							 { sum += ag; });
					angle = sum / angle_mean_filter.size();
				}
				else
				{
					/// 普通倾角测量模式

					// double tmp = atan(sqrt(acc_affter_calib.x()*acc_affter_calib.x() + acc_affter_calib.y()* acc_affter_calib.y()) / acc_affter_calib.z());
					double tmp = atan(-acc_affter_calib.y() / sqrt(acc_affter_calib.z() * acc_affter_calib.z() + acc_affter_calib.x() * acc_affter_calib.x()));
					// if(acc_affter_calib.x()>0) tmp = abs(tmp);
					// else tmp = -abs(tmp);
					/// 滑动窗均值滤波
					angle_mean_filter.push_back(tmp);
					while (angle_mean_filter.size() > 50)
					{
						angle_mean_filter.pop_front();
					}
					double sum = 0;
					for_each(angle_mean_filter.begin(), angle_mean_filter.end(),
							 [&](double ag)
							 { sum += ag; });
					tmp = sum / angle_mean_filter.size();
					angle = tmp / M_PI * 180;
				} /// 得到角度测量结果

				/// 开始拼装json
				json j;
				j["ID"] = ID;
				j["measurement mode"] = is_measure_rams ? "RAMS" : "Tilt";
				// j["msg mode"] = is_tx_mavlink?"mavlink":"string";
				j["run time"] = millis() * 1.0 / 1000;
				j["is moving"] = (sta == IMU::STATE::MOVING) ? "Yes" : "No";
				j["angle"] = static_cast<double>(static_cast<int>(angle * 10000)) / 10000;
				if (is_measure_rams)
				{
					if (!imu->is_init_first_acc())
					{
						j["ERROR"] = "Please send cmd: SET_ZERO_POINT!";
					}
				}
				string s = j.dump(4);
			
				//2023 -11-28
				if(send_only_reply){
					std:: string msg=generate_send_msg("01", is_measure_rams);
					master1->send_string(msg);
					send_only_reply--;//send 1 

				}
				
				master1->send_string(s);
			}/// json发送测量结果完成
		}/// 发送测量结果完成
		//2023-11-28
		else{
			 if(is_first_stop){
			 	is_first_stop=false;
			    std:: string msg=generate_send_msg("02", is_measure_rams);
				master1->send_string(msg);
		 }

		}
        
        //控制发送的频率  50ms
		if (run_time_us > micros())
		{
			usleep(sendPeriod);
		}
		else
		{
			unsigned int t = micros() - run_time_us;
			if (t < sendPeriod)
			{
				usleep(sendPeriod - t);
			}
		}
	}

	return 0;
}



void signalHandler(int signum)
{
	std::cout << "Interrupt signal (" << signum << ") received.\n";
	delete master1;
	delete imu;

	exit(signum);
}

void recv_callback(mavlink_message_t &msg)
{
	// std::cout << "CMD" << std::endl;
	is_tx_mavlink = true;//important
	if (msg.msgid == MAVLINK_MSG_ID_ACC_CMD)
	{
		uint8_t cmd = mavlink_msg_acc_cmd_get_cmd(&msg);
		switch (cmd)
		{
		case START_TX:
			is_tx = true;

#if DG
			std::cout << "START_TX" << std::endl;
#endif
			break;
		case STOP_TX:
			is_tx = false;
			is_tx_mavlink = 0;
#if DG
			std::cout << "STOP_TX" << std::endl;
#endif
			break;
		case GET_CALIB:
#if DG
			std::cout << "GET_CALIB" << std::endl;
#endif
			// transmit calib
			is_send_cali = true;
			break;
		case CAL_ROT_AXIS:
#if DG
			std::cout << "CAL_ROT_AXIS" << std::endl;
#endif
			is_cal_rot_axis = true;
			break;
		case SET_ZERO_POINT:
#if DG
			std::cout << "SET_ZERO_POINT" << std::endl;
#endif
			is_set_zero_point = true;
			break;
		case CHANGE_MSG_MODE:

			is_tx_mavlink = !is_tx_mavlink;
			break;
		case CHANGE_MEASURE_MODE:
			is_measure_rams = !is_measure_rams;
			break;
		}
	}
	else if (msg.msgid == MAVLINK_MSG_ID_ACC_CALIB)
	{
		std::cout << "GET ACC CALIB DATA" << std::endl;
		save_acc_cali(msg);
	}
}

void recv_callback_udp(mavlink_message_t &msg)
{
	// std::cout << "CMD" << std::endl;
	is_tx_mavlink = true;//important
	if (msg.msgid == MAVLINK_MSG_ID_ACC_CMD)
	{
		uint8_t cmd = mavlink_msg_acc_cmd_get_cmd(&msg);
		switch (cmd)
		{
		case START_TX:
			is_tx = true;

#if DG
			std::cout << "START_TX" << std::endl;
#endif
			break;
		case STOP_TX:
			is_tx = false;
			is_tx_mavlink = 0;
#if DG
			std::cout << "STOP_TX" << std::endl;
#endif
			break;
		case GET_CALIB:
#if DG
			std::cout << "GET_CALIB" << std::endl;
#endif
			// transmit calib
			is_send_cali = true;
			break;
		case CAL_ROT_AXIS:
#if DG
			std::cout << "CAL_ROT_AXIS" << std::endl;
#endif
			is_cal_rot_axis = true;
			break;
		case SET_ZERO_POINT:
#if DG
			std::cout << "SET_ZERO_POINT" << std::endl;
#endif
			is_set_zero_point = true;
			break;
		case CHANGE_MSG_MODE:

			is_tx_mavlink = !is_tx_mavlink;
			break;
		case CHANGE_MEASURE_MODE:
			is_measure_rams = !is_measure_rams;
			break;
		}
	}
	else if (msg.msgid == MAVLINK_MSG_ID_ACC_CALIB)
	{
		std::cout << "GET ACC CALIB DATA" << std::endl;
		save_acc_cali(msg);
	}
}

// 生成格式为 "04[ID][cmd]00" 的动态msg字符串
std::string generate_msg(const std::string& cmd) {
	std::string deviceID;
	if (ID/10==0){
		deviceID="0"+std::to_string(ID);
	}else {
		deviceID=std::to_string(ID);
	}
    std::ostringstream oss;
    oss << "04" 
        << deviceID
        << cmd 
        << "00";
    return oss.str();
}
void recv_callback(std::string& msg){
	//>TCP没有使用
	return ;
}

void recv_callback_udp(std::string &msg)
{
	is_tx_mavlink = false;
	if (msg == CMD_01)
	{
		is_tx = true;
		//保证只发一次
		send_only_reply=1; 
	}
	else if (msg == CMD_02)
	{	
		is_tx = false;
	}
	
	else if (msg == CMD_07)
	{
		is_cal_rot_axis = true;
	}
	else if (msg == CMD_05)
	{
		is_set_zero_point = true;
		send_pre_string=SET_ZERO;
		
	}
	else if (msg == CMD_04)
	{
		is_measure_rams = !is_measure_rams;
		is_tx_device_info = true;
		send_pre_string=CHANGE_MODE;
	
	}
	else if (msg == CMD_06)
	{
		is_send_rot_axis = true;
	}
	else if (msg == CMD_03)
	{
		is_tx_device_info = true;
		send_pre_string=GET_DEVICE;
	}
}
void save_acc_cali(mavlink_message_t &msg)
{
	double mat[9];
	Vector3d bias;
	Matrix3d scale_mat;
	Matrix3d mis_mat;

	mavlink_msg_acc_calib_get_bias_vec(&msg, mat);
	bias = Eigen::Map<const Eigen::Matrix<double, 3, 1>>(mat);
	mavlink_msg_acc_calib_get_scale_mat(&msg, mat);
	scale_mat = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(mat);
	mavlink_msg_acc_calib_get_mis_mat(&msg, mat);
	mis_mat = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(mat);
	std::string filename = "acc.calib";
	std::ofstream file(filename.data());
	if (file.is_open())
	{
		file << mis_mat << std::endl
			 << std::endl
			 << scale_mat << std::endl
			 << std::endl
			 << bias << std::endl
			 << std::endl;
	}
	file.close();
}
 
void save_rot_axis(Eigen::Vector3d r_ax)
{
	std::string filename = "rams_config.json";
	std::ifstream file(filename.data());
	json j;
	if (file.is_open())
	{
		file >> j;
		file.close();
	}
	j["rotation axis"]["x"] = r_ax[0];
	j["rotation axis"]["y"] = r_ax[1];
	j["rotation axis"]["z"] = r_ax[2];
	std::ofstream ofile(filename.data());
	if (ofile.is_open())
	{
		ofile << std::setw(4) << j << std::endl;
		ofile.close();
	}

}

/**
 * @brief 载入本地加速度计标定
 * 打开的文件名为"acc.calib"
 */
void get_cali_data()
{
	double mat[9] = {0};
	// double scale_mat[9];
	// double bias_mat[3];
	std::string filename = "acc.calib";
	std::ifstream file(filename.data());
	if (file.is_open())
	{
		for (int i = 0; i < 9; ++i)
		{
			file >> mat[i];
		}
		//使用Eigen的Map函数将mat数组映射到一个3x3的Eigen::Matrix对象mis_mat
		mis_mat = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(mat);
		for (int i = 0; i < 9; ++i)
		{
			file >> mat[i];
		}
		scale_mat = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(mat);
		for (int i = 0; i < 3; ++i)
		{
			file >> mat[i];
		}
		bias = Eigen::Map<const Eigen::Matrix<double, 3, 1>>(mat);
		file.close();
	}
	else
	{
		bias << 0, 0, 0;
		mis_mat << 1, 0, 0,
			0, 1, 0,
			0, 0, 1;
		scale_mat << 1, 0, 0,
			0, 1, 0,
			0, 0, 1;
	}
}

void get_rot_axis_from_file(Eigen::Vector3d &r_ax)
{
	std::string filename = "rot_axis.data";
	std::ifstream file(filename.data());
	if (file.is_open())
	{
		for (int i = 0; i < 3; ++i)
		{
			file >> r_ax[i];
		}
		file.close();
	}
	else
	{
		r_ax << 1, 0, 0;
	}
}

/**
 * @brief 发送加速度计标定数据
 * 使用mavlink给上位机发送加速度计标定数据
 * @param msg mavlink_acc_calib_t
 */
void tx_cali_data(mavlink_message_t &msg)
{
	double mis_mat[9];
	double scale_mat[9];
	double bias_mat[3];
	std::string filename = "acc.calib";
	std::ifstream file(filename.data());
	if (file.is_open())
	{
		for (int i = 0; i < 9; ++i)
		{
			file >> mis_mat[i];
		}
		for (int i = 0; i < 9; ++i)
		{
			file >> scale_mat[i];
		}
		for (int i = 0; i < 3; ++i)
		{
			file >> bias_mat[i];
		}
	}
	file.close();
	mavlink_msg_acc_calib_pack(1, 2, &msg, millis() / 1000, mis_mat, scale_mat, bias_mat);
}

void write_config_json()
{
	json j;
	j["ID"] = 1;
	j["measurement mode"] = "Tilt";
	j["msg mode"] = "json";
	j["rotation axis"]["x"] = 0.999843;
	j["rotation axis"]["y"] = 0.0162875;
	j["rotation axis"]["z"] = -0.00696218;
	j["is tx"] = false;
	string s = j.dump(4);
	std::string filename = "rams_config.json";
	std::ofstream file(filename.data());
	if (file.is_open())
	{
		// file << s;
		file << std::setw(4) << j << std::endl;
		file.close();
	}
}
void write_config_json(json &j)
{
	string s = j.dump(4);
	std::string filename = "rams_config.json";
	std::ofstream file(filename.data());

	if (file.is_open())
	{
		// file << s;
		file << std::setw(4) << j << std::endl;
		file.close();
	}
}

/**
 * @brief 载入配置文件
 * 包括旋转轴、测量模式、是否发送模式
 * @param r_ax 保存旋转轴的地方
 * @return json 文件中的json数据
 */
json load_config(Eigen::Vector3d &r_ax)
{
	std::string filename = "rams_config.json";
	std::ifstream file(filename.data());
	json j;

	if (file.is_open())
	{
		file >> j;
		file.close();
	}
	if (j["measurement mode"] == "Tilt")
	{
		is_measure_rams = false;
	}
	else
	{
		is_measure_rams = true;
	}
	is_tx = j["is tx"];
	r_ax[0] = j["rotation axis"]["x"];
	r_ax[1] = j["rotation axis"]["y"];
	r_ax[2] = j["rotation axis"]["z"];
	cout << j;
	return j;
}

// 生成标准消息模板
std::string generate_send_msg(const std::string& cmd_code, bool is_high_precision) {
    std::ostringstream oss;
	std::string deviceID;
	if(ID/10==0){
		deviceID="0"+std::to_string(ID);
	}else {
		deviceID=std::to_string(ID);
	}
    oss << "55"                            // 固定头
        << "04"                            // 协议版本号
        <<deviceID
        << cmd_code                        // 命令码（03/04/05）
        << (is_high_precision ? "02" : "01") // 精度标志
        << "00AA";                         // 固定尾
    return oss.str();
}
