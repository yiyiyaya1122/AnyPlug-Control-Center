#ifndef _BERXEL_CAMERA_ROS2_DRIVER_H_
#define _BERXEL_CAMERA_ROS2_DRIVER_H_

#include <iostream>
#include <map>
#include <eigen3/Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <console_bridge/console.h>
#include <image_transport/image_transport.hpp>
#include <plug_interface/srv/get_image.hpp>

#include <rcl/time.h>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>

// #include <pcl_conversions/pcl_conversions.h>
#include <thread>
#include <mutex>
#include <condition_variable>

#include <BerxelHawkContext.h>
#include <BerxelHawkDefines.h>
#include <BerxelHawkDevice.h>
#include <BerxelHawkFrame.h>

#include <atomic>
#include <memory>
#include "berxel_camera_ros2_define.h"

using namespace berxel;

namespace berxel_ros2
{

#define  M_PI  3.14159265358979323846

class AlignedRgbdPublisher;

class BerxelCameraDriver : public rclcpp::Node
{
public:
    BerxelCameraDriver();
    ~BerxelCameraDriver();

    int32_t init();

private:
#ifdef _WIN32
	static void _stdcall onDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, BerxelHawkDeviceStatus deviceState, void* pUserData);
	static void _stdcall onNewFrameCallback(BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame, void* pUserData);
#else
    static void __attribute__((__stdcall__)) onDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, BerxelHawkDeviceStatus deviceState, void* pUserData);
	static void __attribute__((__stdcall__)) onNewFrameCallback(BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame, void* pUserData);
#endif
    static void* berxelDataKeepLiveThread(void *obj);
	void berxelDepthStreamMonitor();

    int processDeviceStatusChange(const char* deviceUri, const char* deviceSerialNumber, BerxelHawkDeviceStatus deviceState);
    void berxelFrameCallback(BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame);

	void getParameters();
	int32_t startCamera();
	void createPublishers();

	void destroyDevice();

	void berxelColorFrameCallback(BerxelHawkFrame* pFrame);
	void berxelDepthFrameCallback(BerxelHawkFrame* pFrame);
	void berxelIrFrameCallback(BerxelHawkFrame* pFrame);
	void getImage(const plug_interface::srv::GetImage::Request::SharedPtr request,
		plug_interface::srv::GetImage::Response::SharedPtr response);
	void berxelPublishTF();
	void convertDepthToPointCloud(BerxelHawkFrame* pFrame ,BerxelHawkPoint3D* pPointClouds);
	inline void convertDepthToCv16UC(uint16_t* pDepth, uint16_t* pCv16UC1,  int width, int height, BerxelHawkPixelType pixelType);

	void initCameraIntrinsic();
	void updateCameraInfo(berxel::BerxelHawkStreamType type);
	rclcpp::Time timesamp2rostime(uint64_t timesamp);

	void processStreamRecovery();
	int32_t restartCameraStreamsLocked();
	static bool isStreamFramePayloadValid(BerxelHawkFrame* pFrame, BerxelHawkStreamType streamType);
	void trackStreamFrameValidity(BerxelHawkStreamType streamType, BerxelHawkFrame* pFrame);

private:
	BerxelHawkDeviceIntrinsicParams				m_DeviceIntrinsicParams;
	BerxelHawkCameraIntrinsic 					m_rgbIntrinsicParams;
	BerxelHawkCameraIntrinsic 					m_irIntrinsicParams;
	BerxelHawkCameraIntrinsic 					m_depthIntrinsicParams;
	BerxelHawkCameraIntrinsic 					m_rotaParams;
	BerxelHawkContext*   						m_pContext = NULL;
	BerxelHawkDevice*    						m_pHawkDevice = NULL;
	BerxelHawkDeviceInfo 						m_CurrentDeviceInfo;

	//pthread_mutex_t 							m_mutex_cb;
	//pthread_t									m_nThreadID;
	std::mutex									m_mutex;
	std::thread									m_nThreadID;

	rclcpp::Logger 								m_berxelLogger = rclcpp::get_logger("Berxel_Camera_Node");
	std::atomic_bool							m_bHeartbeat;
	std::atomic_uint32_t						m_nConsecutiveInvalidColorFrames{0};
	std::atomic_uint32_t						m_nConsecutiveInvalidDepthFrames{0};
	std::atomic_bool							m_bStreamRestartRequested{false};
	std::atomic_bool							m_bStreamRestartInProgress{false};

	bool 										m_bEnableDepth = false;
	bool 										m_bEnableColor = false;
	bool 										m_bEnableIr	= false;
	bool										m_bEnablePointCloud = false;
	bool										m_bOrderedCloudPoint = false;
	bool										m_bEnableRegistration = false;
	bool										m_bEnableDenoise = false;
	bool										m_bEnableDenoiseFilter = false;
	bool										m_bEnableDeviceTimestamp = false;
	bool										m_bEnableTemperatureCompensation = false;
	bool										m_bEnableSetDepthConfidence = false;
	bool										m_bEnableDepthAE = true;
	bool										m_bEnableEdgeOptimization = false;
	bool										m_bEnableHightFpsMode = false;
	bool										m_bEnableAEGainRange = false;
	bool										m_bThreadRunning = false;
	bool										m_bStreamRunning = false;
	bool										m_bDataMonitor = false;
	bool										m_bEnableStreamRecovery = true;
	bool										m_bOptimizeXDirection = true;
	bool										m_bOptimizeYDirection = true;
	bool										m_bOptimizePrecision = true;

	int											m_nDepthWidth = 640;
	int											m_nDepthHeight = 400;
	int											m_nColorWidth = 640;
	int											m_nColorHeight = 400;
	int											m_nIrWidth = 640;
	int											m_nIrHeight = 400;
	int											m_nDepthFps = 30;
	double										m_alignedRgbdFps = 15.0;
	int											m_nStreamFlag = 0;
	int											m_nStreadmType = 0;
	int											m_nDeviceBus = 0;
	int											m_nDepthConfidence = 3;
	int											m_nDepthElectricCurrent = 15;
	int											m_nDepthExposureTime = 33;
	int											m_nDepthGain = 1;
	int											m_nDepthAEGainRangeMin = 1;
	int											m_nDepthAEGainRangeMax = 4;
	int											m_nInvalidFramesBeforeRestart = 30;

    float 										m_camera_link_x;
	float 										m_camera_link_y;
	float 										m_camera_link_z;
	float 										m_camera_link_roll;
	float 										m_camera_link_pitch;
	float 										m_camera_link_yaw;
    float 										m_camera_rgb_frame_x;
	float 										m_camera_rgb_frame_y;
	float 										m_camera_rgb_frame_z;
	float 										m_camera_rgb_frame_roll;
	float 										m_camera_rgb_frame_pitch;
	float 										m_camera_rgb_frame_yaw;
    float 										m_camera_depth_frame_x;
	float 										m_camera_depth_frame_y;
	float 										m_camera_depth_frame_z;
	float 										m_camera_depth_frame_roll;
	float 										m_camera_depth_frame_pitch;
	float 										m_camera_depth_frame_yaw;
    float 										m_camera_rgb_optical_frame_x;
	float 										m_camera_rgb_optical_frame_y;
	float 										m_camera_rgb_optical_frame_z;
	float 										m_camera_rgb_optical_frame_roll;
	float 										m_camera_rgb_optical_frame_pitch;
	float 										m_camera_rgb_optical_frame_yaw;
    float 										m_camera_depth_optical_frame_x;
	float 										m_camera_depth_optical_frame_y;
	float 										m_camera_depth_optical_frame_z;
	float 										m_camera_depth_optical_frame_roll;
	float 										m_camera_depth_optical_frame_pitch;
	float 										m_camera_depth_optical_frame_yaw;

	float					     				m_fxcxArray[1280] = { 0 };
	float						 				m_fycyArray[1280] = { 0 };
	float                        				m_curFx  = 0;
	float                        				m_curCx  = 0;

	std::string 								m_base_frame_id;
	std::string 								m_camera_frame_id;
	std::string 								m_depth_frame_id;
	std::string 								m_color_frame_id;
	std::string 								m_ir_frame_id;
	std::string 								m_depth_optical_frame_id;
	std::string 								m_color_optical_frame_id;
	std::string 								m_ir_optical_frame_id;
	std::string									m_str_serial_num;
	std::string 								m_str_device_name;
	std::string									m_str_device_port;
	rclcpp::Clock 								m_rosClock;

	berxel::BerxelHawkPoint3D* 					m_pPointClouds;

	image_transport::Publisher 					m_imgDepthPublish;
	image_transport::Publisher					m_imgColorPublish;
	image_transport::Publisher 					m_imgIrPublish;

	rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr 		m_pDepthInfoPublish;
	rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr 		m_pColorInfoPublish;
	rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr 		m_pIrInfoPublish;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr 	m_pCloudPointPublish;
	rclcpp::Service<plug_interface::srv::GetImage>::SharedPtr	m_getImageSrv;
	std::unique_ptr<AlignedRgbdPublisher>		m_alignedRgbd;
	std::mutex									m_latestImagesMutex;
	std::condition_variable						m_latestImagesCv;
	sensor_msgs::msg::Image::SharedPtr				m_latestColorImage;
	sensor_msgs::msg::Image::SharedPtr				m_latestDepthImage;

	rclcpp::Time								m_lastColorPublishTime;
	rclcpp::Time								m_lastDepthPublishTime;
	bool										m_bColorPublishTimeInitialized = false;
	bool										m_bDepthPublishTimeInitialized = false;
	static constexpr double						kPublishIntervalWarnMs = 300.0;
	static constexpr double						kMinStreamRestartIntervalSec = 5.0;

	rclcpp::TimerBase::SharedPtr				m_streamRecoveryTimer;
	rclcpp::Time								m_lastStreamRestartTime;
	bool										m_bStreamRestartTimeInitialized = false;

	std::shared_ptr<tf2_ros::StaticTransformBroadcaster> 			m_static_tf_broadcaster;

	//std::map<BerxelHawkStreamType, sensor_msgs::msg::CameraInfo::SharedPtr> m_cameraInfo;
	std::map<BerxelHawkStreamType, sensor_msgs::msg::CameraInfo> m_cameraInfo;
	std::map<BerxelHawkStreamType, BerxelHawkCameraIntrinsic> m_cameraIntrinsic;

	// image_transport::CameraPublisher 			m_imgDepthPublish;
	// image_transport::CameraPublisher 			m_imgColorPublish;
	// image_transport::CameraPublisher 			m_imgIrPublish;
};

}

#endif