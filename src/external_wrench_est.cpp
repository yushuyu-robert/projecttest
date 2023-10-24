#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <std_msgs/Bool.h>
#include <stdio.h>
#include <stdlib.h>
#include <iostream>
#include <sstream>
#include <fstream>
#include <vector>
#include <string>
#include <iomanip>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <Eigen/Dense>
#include <sensor_msgs/Imu.h>
#define GRAVITY 9.8

double delta_t = 0.01;
geometry_msgs::Point main_velocity, main_eular_angles, main_body_rates;
geometry_msgs::Point thrust,torque;
sensor_msgs::Imu imu_data;
geometry_msgs::Point linear_acc, angle_vel;
void main_velocity_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    main_velocity = *msg;
}
//attitude back, chk
void main_eular_angles_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
	main_eular_angles = *msg;
}
//body rates back,chk
void main_body_rates_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    main_body_rates = *msg;
}

void thrust_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    thrust = *msg;
}

void torque_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    torque = *msg;
}
// mass param list
void linear_acc_angle_vel_cb(const sensor_msgs::Imu::ConstPtr& msg)
{
    imu_data = *msg;
    linear_acc.x = imu_data.linear_acceleration.x;
    linear_acc.y = -imu_data.linear_acceleration.y;
    linear_acc.z = -imu_data.linear_acceleration.z;

    angle_vel.x = imu_data.angular_velocity.x;
    angle_vel.y = -imu_data.angular_velocity.y;
    angle_vel.z = -imu_data.angular_velocity.z;
}


Eigen::Matrix3d euler_to_rotation_mat(geometry_msgs::Point angle)
{
    Eigen::Matrix3d mat;
	mat(0,0)=cos(angle.y)*cos(angle.z);
	mat(0,1)=sin(angle.x)*sin(angle.y)*cos(angle.z)-cos(angle.x)*sin(angle.z);
	mat(0,2)=cos(angle.z)*sin(angle.y)*cos(angle.x)+sin(angle.z)*sin(angle.x);
	mat(1,0)=cos(angle.y)*sin(angle.z);
	mat(1,1)=sin(angle.z)*sin(angle.y)*sin(angle.x)+cos(angle.z)*cos(angle.x);
	mat(1,2)=sin(angle.z)*sin(angle.y)*cos(angle.x)-cos(angle.z)*sin(angle.x);
	mat(2,0)=-sin(angle.y);
	mat(2,1)=sin(angle.x)*cos(angle.y);
	mat(2,2)=cos(angle.x)*cos(angle.y);
	//ROS_INFO_STREAM(mat);
	return mat;
}

Eigen::Matrix3d pos_mat(double x,double y,double z)
{
	Eigen::Matrix3d s;
	s(0,0)=s(1,1)=s(2,2)=0;
	s(0,1)=-z;
	s(0,2)= y;
	s(1,0)= z;
	s(1,2)=-x;
	s(2,0)=-y;
	s(2,1)= x;
	return s;
}


void differentiator_lastest(Eigen::Vector3d *last,Eigen::Vector3d *now,Eigen::Vector3d *re,double h)
{
    *re = (*now-*last)/h;

    // *re->x = (*now->x-*last->x)/h;
}


int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_node");
	ros::NodeHandle nh;
    ros::Rate rate(100.0);


    ros::Subscriber main_velocity_sub = nh.subscribe<geometry_msgs::Point>
	("/main_velocity",1,main_velocity_sub_cb);
	ros::Subscriber main_eular_angles_sub = nh.subscribe<geometry_msgs::Point>
	("/main_euler_angles",1,main_eular_angles_sub_cb);
	ros::Subscriber main_body_rates_sub = nh.subscribe<geometry_msgs::Point>
	("/main_body_rates",1,main_body_rates_sub_cb);

    ros::Subscriber thrust_sub = nh.subscribe<geometry_msgs::Point>
    ("/thrust_value",1,thrust_sub_cb);
    ros::Subscriber torque_sub = nh.subscribe<geometry_msgs::Point>
    ("/thrust_value",1,torque_sub_cb);

    ros::Subscriber linear_acc_angle_vel_sub = nh.subscribe<sensor_msgs::Imu>
    ("/imu/data",1, linear_acc_angle_vel_cb);

    ros::Publisher ext_thrust_pub = nh.advertise<geometry_msgs::Point>
    ("/ext_thrust",10);
    ros::Publisher ext_torque_pub = nh.advertise<geometry_msgs::Point>
    ("/ext_torque",10);

    Eigen::Matrix3d I, zero;
    // 将矩阵设置为单位矩阵
    I.setIdentity();
    zero.setIdentity();

    double k_lf = 1;
    double platform_mass = 2.9;//1.67; // mass of linear platform
    double fly1_mass = 1.7;
    double fly2_mass = 1.7;
    double fly3_mass = 1.7;
    double sys_mass = fly1_mass+fly2_mass+fly3_mass+platform_mass;

    geometry_msgs::Point fly1_pos, fly2_pos, fly3_pos, I_platform, tool_pos,I_sys;
       //fly1_position  0.0124;
    fly1_pos.x = 0;
    fly1_pos.y = 0;
    fly1_pos.z = -0.04135;
//fly2_positon
    fly2_pos.x = 1.1;//0.94;
    fly2_pos.y = 0;
    fly2_pos.z = -0.04135;
//fly3_positon
    fly3_pos.x = -1.1;//-0.94;
    fly3_pos.y = 0;
    fly3_pos.z = -0.04135;
// inertia of linear platform
    I_platform.x = 0.0035;//0.0011; // inertia of linear platform
    I_platform.y = 1.6250;//0.6929;
    I_platform.z = 1.2794;//0.8232;

    tool_pos.x = 0;
    tool_pos.y = 0;
    tool_pos.z = -0.04135;

    I_sys.x =  I_platform.x + 
               fly1_mass*(fly1_pos.y*fly1_pos.y+fly1_pos.z*fly1_pos.z)+
               fly2_mass*(fly2_pos.y*fly2_pos.y+fly2_pos.z*fly2_pos.z)+
               fly3_mass*(fly3_pos.y*fly3_pos.y+fly3_pos.z*fly3_pos.z);

    // I_sys.x = 3;

    I_sys.y =  I_platform.y + 
               fly1_mass*(fly1_pos.x*fly1_pos.x+fly1_pos.z*fly1_pos.z)+
               fly2_mass*(fly2_pos.x*fly2_pos.x+fly2_pos.z*fly2_pos.z)+
               fly3_mass*(fly3_pos.x*fly3_pos.x+fly3_pos.z*fly3_pos.z);

    I_sys.z =  I_platform.z + 
               fly1_mass*(fly1_pos.x*fly1_pos.x+fly1_pos.y*fly1_pos.y)+
               fly2_mass*(fly2_pos.x*fly2_pos.x+fly2_pos.y*fly2_pos.y)+
               fly3_mass*(fly3_pos.x*fly3_pos.x+fly3_pos.y*fly3_pos.y);

    // Eigen::VectorXf kesi, G, U,  Fe_last;
    Eigen::Matrix3d J;
    J.setIdentity();
    J(0,0) = I_sys.x;
    J(1,1) = I_sys.y;
    J(2,2) = I_sys.z;
    
    Eigen::Matrix<double, 6, 6> M,C; // M, C matrix define
    Eigen::Matrix<double, 6, 1> dot_kesi, kesi, G, U, Fe, Fe_last;
  
    // Eigen::Matrix<double, 6, 1> ;
    Fe(0,0) = Fe(1,0) = Fe(2,0) = Fe(3,0) = Fe(4,0) = Fe(5,0) = 0;
    Fe_last = Fe;

    M.block<3, 3>(0, 0)= sys_mass*I;
    M.block<3,3>(0,3) = zero;
	M.block<3,3>(3,0) = zero;
	M.block<3,3>(3,3) = J;

    Eigen::Vector3d vector3_zero;
	vector3_zero(0)=vector3_zero(1)=vector3_zero(2) =0;
    G.block<3,1>(3,0) = vector3_zero;
    // define R matrix
    Eigen::Matrix3d R; 
    R.setIdentity();
    Eigen::Vector3d e3;
    e3(0)=0; e3(1)=0; e3(2)=1;

    Eigen::Matrix3d omega0_s;
    Eigen::Vector3d angle_vel_last, angle_vel_eigen,angle_acc;

    geometry_msgs::Point thrust_ext,torque_ext;
    while (ros::ok())
    {
        ROS_INFO_STREAM("M: "<<M);

        R = euler_to_rotation_mat(main_eular_angles);
        G.block<3,1>(0,0) = -sys_mass*GRAVITY*R.transpose()*e3;

        omega0_s = pos_mat(main_body_rates.x, main_body_rates.y, main_body_rates.z); 
        C.block<3,3>(0,0) = sys_mass*omega0_s;
        C.block<3,3>(0,3) = zero;
        C.block<3,3>(3,0) = zero;
        C.block<3,3>(3,3) = -J*omega0_s;

        U(0,0) = thrust.x;
        U(1,0) = thrust.y;
        U(2,0) = thrust.z;
        U(3,0) = torque.x;
        U(4,0) = torque.y;
        U(5,0) = torque.z;

        kesi(0,0) = main_velocity.x;
        kesi(1,0) = main_velocity.y;
        kesi(2,0) = main_velocity.z;
        kesi(3,0) = main_body_rates.x;
        kesi(4,0) = main_body_rates.y;
        kesi(5,0) = main_body_rates.z;

        angle_vel_eigen(0) = angle_vel.x;
        angle_vel_eigen(1) = angle_vel.y;
        angle_vel_eigen(2) = angle_vel.z;

        differentiator_lastest(&angle_vel_last,&angle_vel_eigen,&angle_acc,delta_t);
        angle_vel_last = angle_vel_eigen;

        dot_kesi(0,0) = linear_acc.x;
        dot_kesi(1,0) = linear_acc.y;
        dot_kesi(2,0) = linear_acc.z;

        dot_kesi(3,0) = angle_acc(0);
        dot_kesi(4,0) = angle_acc(1);
        dot_kesi(5,0) = angle_acc(2);
        // ROS_INFO_STREAM(Fe);
        // ROS_INFO_STREAM(Fe_last);
        // Fe = M*dot_kesi+C*kesi+G-U;
        Fe = Fe_last+ k_lf*(M*dot_kesi+C*kesi-Fe_last-U+G)*delta_t;
        Fe_last  = Fe;

        Eigen::Vector3d thu,tor;
        thu = Fe.head(3);
        tor = Fe.tail(3);

        thu = R*thu;
        tor = R*tor;

        thrust_ext.x = thu(0);
        thrust_ext.y = thu(1);
        thrust_ext.z = thu(2);
        torque_ext.x = tor(0);
        torque_ext.y = tor(1);
        torque_ext.z = tor(2);

        ext_thrust_pub.publish(thrust_ext);
        ext_torque_pub.publish(torque_ext);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;

}