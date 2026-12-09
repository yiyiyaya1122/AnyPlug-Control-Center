#ifndef _BERXEL_ALIGNED_RGBD_PUBLISHER_H_
#define _BERXEL_ALIGNED_RGBD_PUBLISHER_H_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include <plug_interface/msg/aligned_rgbd.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace berxel_ros2
{

class AlignedRgbdPublisher
{
public:
	AlignedRgbdPublisher(rclcpp::Node * node, rclcpp::Logger logger, double fps, bool alignment_enabled);
	~AlignedRgbdPublisher();

	void setStreaming(bool streaming);
	void onColor(const sensor_msgs::msg::Image::SharedPtr & image, const sensor_msgs::msg::CameraInfo & camera_info);
	void onDepth(const sensor_msgs::msg::Image::SharedPtr & image);

private:
	enum class WarnReason
	{
		ColorOrphan,
		DepthOrphan,
		StampDelta,
		Resolution,
		AlignOff,
		EncodeColor,
		EncodeDepth,
		ColorStall,
		DepthStall,
		Count
	};

	struct Frame
	{
		int64_t stamp_ns{0};
		std::chrono::steady_clock::time_point arrival{};
		sensor_msgs::msg::Image::SharedPtr image;
		sensor_msgs::msg::CameraInfo camera_info;
	};

	struct Job
	{
		sensor_msgs::msg::Image::SharedPtr color;
		sensor_msgs::msg::Image::SharedPtr depth;
		sensor_msgs::msg::CameraInfo camera_info;
		int64_t color_stamp_ns{0};
		int64_t depth_stamp_ns{0};
	};

	static int64_t stampNs(const sensor_msgs::msg::Image & image);

	void onFrame(bool is_color, Frame frame);
	void expireFrames();
	void trimFrames(std::deque<Frame> & queue, bool is_color);
	void tryMatch();
	void eraseUpTo(std::deque<Frame> & queue, int64_t stamp_ns);
	void noteMatchInterval(int64_t stamp_ns);
	void publishIfDue();
	void checkStall();
	void workerLoop();
	void publishJob(Job job);
	void warnThrottled(WarnReason reason, const std::string & message);

	rclcpp::Node * node_;
	rclcpp::Logger logger_;
	rclcpp::Publisher<plug_interface::msg::AlignedRgbd>::SharedPtr publisher_;
	rclcpp::TimerBase::SharedPtr stall_timer_;

	bool alignment_enabled_{false};
	int64_t interval_ns_{0};

	std::mutex mutex_;
	std::mutex warn_mutex_;
	bool stopped_{false};
	bool streaming_{false};
	std::chrono::steady_clock::time_point grace_start_{};
	std::deque<Frame> color_queue_;
	std::deque<Frame> depth_queue_;
	bool pending_valid_{false};
	Job pending_job_;
	int64_t pending_stamp_ns_{0};
	bool last_pub_valid_{false};
	int64_t last_pub_ns_{0};
	bool have_last_match_{false};
	int64_t last_match_stamp_ns_{0};
	int64_t match_interval_ns_{0};
	bool has_last_color_{false};
	bool has_last_depth_{false};
	std::chrono::steady_clock::time_point last_color_arrival_{};
	std::chrono::steady_clock::time_point last_depth_arrival_{};
	std::chrono::steady_clock::time_point last_warn_[static_cast<int>(WarnReason::Count)]{};
	bool warn_initialized_[static_cast<int>(WarnReason::Count)]{};

	std::mutex job_mutex_;
	std::condition_variable job_cv_;
	bool stop_worker_{false};
	bool job_valid_{false};
	Job job_;
	std::thread worker_;
};

}

#endif
