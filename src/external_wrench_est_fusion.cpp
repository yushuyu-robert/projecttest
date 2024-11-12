// 仿真代码
#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <std_msgs/Bool.h>
#include <Eigen/Dense>
#include <sensor_msgs/Imu.h>
#include <uav_lib/uav_normal_function_03.h>
#include <std_msgs/Float64.h>
#define GRAVITY 9.8

double delta_t = 0.02;
geometry_msgs::Point main_velocity, main_eular_angles, main_body_rates;
geometry_msgs::Point thrust,torque;
sensor_msgs::Imu imu_data;
geometry_msgs::Point linear_acc, angle_vel;
std_msgs::Float64 alpha_msg;

// 2025.7.31 添加磁触觉估计力/力矩的订阅消息
geometry_msgs::Point mag_force_msg, mag_torque_msg;
void mag_force_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    mag_force_msg = *msg;
}

void mag_torque_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    mag_torque_msg = *msg;
}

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
    // ROS_INFO_STREAM("thrust: "<<thrust);
}

void torque_sub_cb(const geometry_msgs::Point::ConstPtr& msg)
{
    torque = *msg;
    // ROS_INFO_STREAM("torque: "<<torque);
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

void alpha_msg_sub_cb(const std_msgs::Float64::ConstPtr& msg)
{
    alpha_msg = *msg;
}

//平台系-->惯性系
Eigen::Matrix3d euler_to_rotation_mat_e(geometry_msgs::Point angle)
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

Eigen::Matrix3d pos_mat_e(double x,double y,double z)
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
    ros::init(argc, argv, "kalman_fusion_node");
	ros::NodeHandle nh;
    ros::Rate rate(50.0);


    ros::Subscriber main_velocity_sub = nh.subscribe<geometry_msgs::Point>
	("/main_velocity",1,main_velocity_sub_cb);
	ros::Subscriber main_eular_angles_sub = nh.subscribe<geometry_msgs::Point>
	("/main_euler_angles",1,main_eular_angles_sub_cb);
	ros::Subscriber main_body_rates_sub = nh.subscribe<geometry_msgs::Point>
	("/main_body_rates",1,main_body_rates_sub_cb);


    // ros::Subscriber main_velocity_sub = nh.subscribe<geometry_msgs::Point>
	// ("/main_velocity_sim",1,main_velocity_sub_cb);
	// ros::Subscriber main_eular_angles_sub = nh.subscribe<geometry_msgs::Point>
	// ("/main_euler_angles_sim",1,main_eular_angles_sub_cb);
	// ros::Subscriber main_body_rates_sub = nh.subscribe<geometry_msgs::Point>
	// ("/main_body_rates_sim",1,main_body_rates_sub_cb);

    ros::Subscriber thrust_sub = nh.subscribe<geometry_msgs::Point>
    ("/thrust_value",1,thrust_sub_cb);
    ros::Subscriber torque_sub = nh.subscribe<geometry_msgs::Point>
    ("/torque_value",1,torque_sub_cb);

    // ros::Subscriber linear_acc_angle_vel_sub = nh.subscribe<sensor_msgs::Imu>
    // ("/imu/data",1, linear_acc_angle_vel_cb);

    ros::Subscriber alpha_msg_sub = nh.subscribe<std_msgs::Float64>
    ("/alpha_msg_pub",1, alpha_msg_sub_cb);

    // 2025.7.31 添加磁触觉估计力/力矩订阅器
    ros::Subscriber mag_force_sub = nh.subscribe<geometry_msgs::Point>
    ("/magnetic_force", 1, mag_force_cb);
    ros::Subscriber mag_torque_sub = nh.subscribe<geometry_msgs::Point>
    ("/magnetic_torque", 1, mag_torque_cb);

    ros::Publisher ext_thrust_pub = nh.advertise<geometry_msgs::Point>
    ("/ext_thrust",10);
    ros::Publisher ext_torque_pub = nh.advertise<geometry_msgs::Point>
    ("/ext_torque",10);

    ros::Publisher ref_thrust_pub = nh.advertise<geometry_msgs::Point>
    ("/ref_thrust",10);
    ros::Publisher ref_torque_pub = nh.advertise<geometry_msgs::Point>
    ("/ref_torque",10);

    Eigen::Matrix3d I, zero;
    // 将矩阵设置为单位矩阵
    I.setIdentity();
    zero.setZero();

    geometry_msgs::Point ref_thrust_value;
    geometry_msgs::Point ref_torque_value;
    ref_thrust_value.x = 5;
    ref_thrust_value.y = 6;
    ref_thrust_value.z = 0;

    ref_torque_value.x = 0;
    ref_torque_value.y = 0;
    ref_torque_value.z = 0;//-4;

    Eigen::Matrix<double, 6, 6> k_lf_mat, K_I;
    K_I.setIdentity();
    k_lf_mat.setIdentity();

    k_lf_mat(0,0) = 4;
    k_lf_mat(1,1) = 6;
    k_lf_mat(2,2) = 4;
    k_lf_mat(3,3) = 2.5;
    k_lf_mat(4,4) = 2.5;
    k_lf_mat(5,5) = 2.5;
    // k_lf_mat(0,0) = 2;
    // k_lf_mat(1,1) = 2;
    // k_lf_mat(2,2) = 2;
    // k_lf_mat(3,3) = 2.5;
    // k_lf_mat(4,4) = 2.5;
    // k_lf_mat(5,5) = 2.5;

    double k_lf = 1;//1;

    float alpha = 30.0;
    float beta = 30.0;

    plant_param plant;
    platform param;
    
    double platform_mass = 1.4;//1.67; // mass of linear platform
    double fly1_mass = 1.58;//1.597,1.95;//
    double fly2_mass = 1.58;//1.604,1.97;//
    double fly3_mass = 1.58;//1.583,1.94;//
    double sys_mass = platform_mass + fly1_mass + fly2_mass + fly3_mass;

    Eigen::Matrix3d J;
    J.setIdentity();
    
    Eigen::Matrix<double, 6, 6> M,C; // M, C matrix define
    Eigen::Matrix<double, 6, 1> dot_kesi, kesi, G, U, Fe, Fe_last;
  
    // Eigen::Matrix<double, 6, 1> ;
    Fe(0,0) = Fe(1,0) = Fe(2,0) = Fe(3,0) = Fe(4,0) = Fe(5,0) = 0;
    Fe_last = Fe;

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
    Eigen::Vector3d linear_vel_last, linear_vel_eigen, linear_main_acc;
    Eigen::Vector3d euler_vel_last, euler_vel_eigen, euler_main_acc;

    linear_vel_last = vector3_zero;
    euler_vel_last = vector3_zero;

    // 2025.7.31 初始化卡尔曼滤波变量
    // 状态向量
    Eigen::Matrix<double, 6, 1> x_k = Eigen::Matrix<double, 6, 1>::Zero(); 
    // 协方差矩阵
    Eigen::Matrix<double, 6, 6> P_k = Eigen::Matrix<double, 6, 6>::Identity() * 0.5; 
    // 过程噪声
    Eigen::Matrix<double, 6, 6> Q_k = Eigen::Matrix<double, 6, 6>::Identity() * 0.01; 
    // 观测噪声
    Eigen::Matrix<double, 12, 12> R_k = Eigen::Matrix<double, 12, 12>::Identity() * 0.1; 
    Eigen::Matrix<double, 12, 6> H_k;
    H_k << Eigen::Matrix<double, 6, 6>::Identity(), Eigen::Matrix<double, 6, 6>::Identity();
    
    geometry_msgs::Point thrust_ext,torque_ext;
    while (ros::ok())
    {
        // ROS_INFO_STREAM("M: "<<M);
        // 初始滤波帧忽略估计
        static int init_count = 0;
        if (++init_count < 10) {
            Fe.setZero();
            Fe_last = Fe;
            thrust_ext.x = thrust_ext.y = thrust_ext.z = 0;
            torque_ext.x = torque_ext.y = torque_ext.z = 0;
            ext_thrust_pub.publish(thrust_ext);
            ext_torque_pub.publish(torque_ext);
            ros::spinOnce();
            rate.sleep();
            continue;
        }

        //平台参数，需要根据变形角度计算
        alpha = alpha_msg.data;
        beta = alpha_msg.data;
        // update param of the platform
        param = plant.output_param(alpha,beta);

        param.sub1.z = -0.04153;
        param.sub2.z = -0.04153;
        param.sub3.z = -0.04153;

        Eigen::Matrix3d J;
        J.setIdentity();
        J(0,0) = param.inertia(0)+
                fly1_mass*(param.sub1.y*param.sub1.y+param.sub1.z*param.sub1.z)+
                fly2_mass*(param.sub2.y*param.sub2.y+param.sub2.z*param.sub2.z)+
                fly3_mass*(param.sub3.y*param.sub3.y+param.sub3.z*param.sub3.z);
        J(1,1) = param.inertia(1)+
                fly1_mass*(param.sub1.x*param.sub1.x+param.sub1.z*param.sub1.z)+
                fly2_mass*(param.sub2.x*param.sub2.x+param.sub2.z*param.sub2.z)+
                fly3_mass*(param.sub3.x*param.sub3.x+param.sub3.z*param.sub3.z);
        J(2,2) = param.inertia(2)+
                fly1_mass*(param.sub1.x*param.sub1.x+param.sub1.y*param.sub1.y)+
                fly2_mass*(param.sub2.x*param.sub2.x+param.sub2.y*param.sub2.y)+
                fly3_mass*(param.sub3.x*param.sub3.x+param.sub3.y*param.sub3.y);

        M.block<3, 3>(0, 0)= sys_mass*I;
        M.block<3,3>(0,3) = zero;
        M.block<3,3>(3,0) = zero;
        M.block<3,3>(3,3) = J;

        R = euler_to_rotation_mat_e(main_eular_angles);
        G.block<3,1>(0,0) = -sys_mass*GRAVITY*R.transpose()*e3;

        omega0_s = pos_mat_e(main_body_rates.x, main_body_rates.y, main_body_rates.z); 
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

        linear_vel_eigen(0) = main_velocity.x;
        linear_vel_eigen(1) = main_velocity.y;
        linear_vel_eigen(2) = main_velocity.z;
        euler_vel_eigen(0) = main_body_rates.x;
        euler_vel_eigen(1) = main_body_rates.y;
        euler_vel_eigen(2) = main_body_rates.z;

        //debug info
        // ROS_INFO_STREAM("velocity: "<<main_velocity);
        // ROS_INFO_STREAM("body_rates: "<<main_body_rates);
        // ROS_INFO_STREAM("angles: "<<main_eular_angles);

        //仿真代码，用速度、角速度微分得到模拟的IMU信息
        differentiator_lastest(&linear_vel_last,&linear_vel_eigen,&linear_main_acc,delta_t);
        differentiator_lastest(&euler_vel_last,&euler_vel_eigen,&euler_main_acc,delta_t);
        linear_vel_last = linear_vel_eigen;
        euler_vel_last = euler_vel_eigen;

        dot_kesi(0,0) = linear_main_acc(0);
        dot_kesi(1,0) = linear_main_acc(1);
        dot_kesi(2,0) = linear_main_acc(2);

        dot_kesi(3,0) = euler_main_acc(0);
        dot_kesi(4,0) = euler_main_acc(1);
        dot_kesi(5,0) = euler_main_acc(2);

        //ROS_INFO_STREAM("dot_kesi: "<<dot_kesi);
        //ROS_INFO_STREAM("kesi: "<<kesi);
        // ROS_INFO_STREAM(Fe);
        // ROS_INFO_STREAM(Fe_last);
        // Fe = M*dot_kesi+C*kesi+G-U;
        // ROS_INFO_STREAM(Fe_last);
        //k_lf
        Fe = Fe_last+ k_lf*(M*dot_kesi+C*kesi-Fe_last-U+G)*delta_t;

        // ROS_INFO_STREAM("temp: "<<k_lf_mat*(M*dot_kesi+C*kesi-Fe_last-U+G)*delta_t);
        // Fe = (k_lf_mat)*M*dot_kesi+ (K_I-k_lf_mat)*Fe_last;
        // Fe = Fe_last+ k_lf_mat*(M*dot_kesi+C*kesi-Fe_last-U+G);//*delta_t;
        Fe_last  = Fe;
        // ROS_INFO_STREAM(Fe);
        
        Eigen::Vector3d thu,tor;
        thu = Fe.head(3);
        tor = Fe.tail(3);

        //坐标系转换，从平台坐标系转换到世界坐标系
        thu = R*thu;
        tor = R*tor;

        //***********卡尔曼滤波融合*******/
        //观测数据构造，平台坐标系
        Eigen::Matrix<double, 12, 1> z_k;
        z_k << mag_force_msg.x, mag_force_msg.y, mag_force_msg.z,
               mag_torque_msg.x, mag_torque_msg.y, mag_torque_msg.z,
               Fe(0), Fe(1), Fe(2), Fe(3), Fe(4), Fe(5); 

        // 1.状态预测
        Eigen::Matrix<double, 6, 1> x_pred = x_k;
        // 2. 计算预测协方差
        Eigen::Matrix<double, 6, 6> P_pred = P_k + Q_k;
        // 3.  计算卡尔曼增益
        Eigen::Matrix<double, 6, 12> K_k = P_pred * H_k.transpose() *
            (H_k * P_pred * H_k.transpose() + R_k).inverse();
        // 4.  更新状态估计
        x_k = x_pred + K_k * (z_k - H_k * x_pred);
        // 5. 更新状态估计均方误差
        P_k = (Eigen::Matrix<double, 6, 6>::Identity() - K_k * H_k) * P_pred;

        //融合后的力/力矩
        Eigen::Vector3d fused_force = x_k.head(3);
        Eigen::Vector3d fused_torque = x_k.tail(3);

        Eigen::Vector3d fused_force_w = R * fused_force;
        Eigen::Vector3d fused_torque_w = R * fused_torque;

        thrust_ext.x = fused_force_w(0);
        thrust_ext.y = fused_force_w(1);
        thrust_ext.z = fused_force_w(2);
        torque_ext.x = fused_torque_w(0);
        torque_ext.y = fused_torque_w(1);
        torque_ext.z = fused_torque_w(2);
        // thrust_ext.x = thu(0);
        // thrust_ext.y = thu(1);
        // thrust_ext.z = thu(2);
        // torque_ext.x = tor(0);
        // torque_ext.y = tor(1);
        // torque_ext.z = tor(2);

        ext_thrust_pub.publish(thrust_ext);
        ext_torque_pub.publish(torque_ext);
        ref_thrust_pub.publish(ref_thrust_value);
        ref_torque_pub.publish(ref_torque_value);

        ROS_INFO_STREAM("ext_thrust: "<<thrust_ext);
        ROS_INFO_STREAM("ext_torque: "<<torque_ext);
        Eigen::VectorXd res = M*dot_kesi + C*kesi + G - U;
        ROS_INFO_STREAM("residual_y: " << res(1));
        ROS_INFO_STREAM("Fe_last_y: " << Fe_last(1));
        ROS_INFO_STREAM("diff_y: " << res(1) - Fe_last(1));
        ros::spinOnce();
        rate.sleep();
    }

    return 0;

}