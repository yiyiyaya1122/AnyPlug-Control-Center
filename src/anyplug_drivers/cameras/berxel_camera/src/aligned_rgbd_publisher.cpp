#include "aligned_rgbd_publisher.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace berxel_ros2
{
namespace
{
constexpr int kJpegQuality = 80;
constexpr int kPngCompression = 3;
constexpr int64_t kSlopNs = 20LL * 1000LL * 1000LL;
constexpr size_t kQueueDepth = 4;
constexpr auto kOrphanAge = std::chrono::milliseconds(50);
constexpr auto kStallAge = std::chrono::milliseconds(300);
constexpr auto kGrace = std::chrono::milliseconds(500);
constexpr auto kWarnPeriod = std::chrono::milliseconds(1000);
}

AlignedRgbdPublisher::AlignedRgbdPublisher(
	rclcpp::Node * node, rclcpp::Logger logger, double fps, bool alignment_enabled)
	: node_(node),
	  logger_(logger),
	  alignment_enabled_(alignment_enabled),
	  grace_start_(std::chrono::steady_clock::now())
{
	if (fps < 1.0) {
		fps = 1.0;
	} else if (fps > 30.0) {
		fps = 30.0;
	}
	interval_ns_ = static_cast<int64_t>(std::llround(1e9 / fps));

	rclcpp::QoS qos(rclcpp::KeepLast(1));
	qos.reliable();
	publisher_ = node_->create_publisher<plug_interface::msg::AlignedRgbd>("aligned_rgbd", qos);
	stall_timer_ = node_->create_wall_timer(
		std::chrono::milliseconds(50),
		[this]() { checkStall(); });
	worker_ = std::thread([this]() { workerLoop(); });
	RCLCPP_INFO(
		logger_,
		"Aligned RGBD on %s at %.1f Hz (color JPEG, depth PNG)",
		publisher_->get_topic_name(), fps);
}

AlignedRgbdPublisher::~AlignedRgbdPublisher()
{
	{
		std::lock_guard<std::mutex> lock(mutex_);
		stopped_ = true;
		streaming_ = false;
		color_queue_.clear();
		depth_queue_.clear();
		pending_valid_ = false;
	}
	stall_timer_.reset();
	{
		std::lock_guard<std::mutex> lock(job_mutex_);
		stop_worker_ = true;
		job_valid_ = false;
	}
	job_cv_.notify_all();
	if (worker_.joinable()) {
		worker_.join();
	}
}

void AlignedRgbdPublisher::setStreaming(bool streaming)
{
	std::lock_guard<std::mutex> lock(mutex_);
	streaming_ = streaming;
	color_queue_.clear();
	depth_queue_.clear();
	pending_valid_ = false;
	last_pub_valid_ = false;
	have_last_match_ = false;
	last_match_stamp_ns_ = 0;
	match_interval_ns_ = 0;
	has_last_color_ = false;
	has_last_depth_ = false;
	grace_start_ = std::chrono::steady_clock::now();
}

int64_t AlignedRgbdPublisher::stampNs(const sensor_msgs::msg::Image & image)
{
	return static_cast<int64_t>(image.header.stamp.sec) * 1000000000LL
		+ static_cast<int64_t>(image.header.stamp.nanosec);
}

void AlignedRgbdPublisher::onColor(
	const sensor_msgs::msg::Image::SharedPtr & image,
	const sensor_msgs::msg::CameraInfo & camera_info)
{
	if (!image) {
		return;
	}
	Frame frame;
	frame.stamp_ns = stampNs(*image);
	frame.arrival = std::chrono::steady_clock::now();
	frame.image = image;
	frame.camera_info = camera_info;
	onFrame(true, std::move(frame));
}

void AlignedRgbdPublisher::onDepth(const sensor_msgs::msg::Image::SharedPtr & image)
{
	if (!image) {
		return;
	}
	Frame frame;
	frame.stamp_ns = stampNs(*image);
	frame.arrival = std::chrono::steady_clock::now();
	frame.image = image;
	onFrame(false, std::move(frame));
}

void AlignedRgbdPublisher::onFrame(bool is_color, Frame frame)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (stopped_ || !streaming_) {
		return;
	}
	if (is_color) {
		last_color_arrival_ = frame.arrival;
		has_last_color_ = true;
		color_queue_.push_back(std::move(frame));
	} else {
		last_depth_arrival_ = frame.arrival;
		has_last_depth_ = true;
		depth_queue_.push_back(std::move(frame));
	}
	tryMatch();
	expireFrames();
	trimFrames(color_queue_, true);
	trimFrames(depth_queue_, false);
}

void AlignedRgbdPublisher::expireFrames()
{
	const auto now = std::chrono::steady_clock::now();
	const bool in_grace = now - grace_start_ < kGrace;
	auto expire = [&](std::deque<Frame> & queue, bool is_color) {
		while (!queue.empty() && now - queue.front().arrival > kOrphanAge) {
			if (!in_grace) {
				warnThrottled(
					is_color ? WarnReason::ColorOrphan : WarnReason::DepthOrphan,
					is_color
						? "Aligned RGBD color frame dropped: no depth within 50 ms"
						: "Aligned RGBD depth frame dropped: no color within 50 ms");
			}
			queue.pop_front();
		}
	};
	expire(color_queue_, true);
	expire(depth_queue_, false);
}

void AlignedRgbdPublisher::trimFrames(std::deque<Frame> & queue, bool is_color)
{
	const bool in_grace = std::chrono::steady_clock::now() - grace_start_ < kGrace;
	while (queue.size() > kQueueDepth) {
		if (!in_grace) {
			warnThrottled(
				is_color ? WarnReason::ColorOrphan : WarnReason::DepthOrphan,
				is_color
					? "Aligned RGBD color frame dropped: no depth within 50 ms"
					: "Aligned RGBD depth frame dropped: no color within 50 ms");
		}
		queue.pop_front();
	}
}

void AlignedRgbdPublisher::tryMatch()
{
	if (color_queue_.empty() || depth_queue_.empty()) {
		publishIfDue();
		return;
	}

	size_t best_color = 0;
	size_t best_depth = 0;
	int64_t best_dt = 0;
	bool found = false;
	for (size_t i = 0; i < color_queue_.size(); ++i) {
		for (size_t j = 0; j < depth_queue_.size(); ++j) {
			int64_t dt = color_queue_[i].stamp_ns - depth_queue_[j].stamp_ns;
			if (dt < 0) {
				dt = -dt;
			}
			if (!found || dt < best_dt) {
				best_dt = dt;
				best_color = i;
				best_depth = j;
				found = true;
			}
		}
	}
	if (!found) {
		return;
	}
	if (best_dt > kSlopNs) {
		char text[96];
		std::snprintf(
			text, sizeof(text),
			"Aligned RGBD timestamp delta %.1f ms exceeds 20 ms",
			static_cast<double>(best_dt) / 1e6);
		warnThrottled(WarnReason::StampDelta, text);
		publishIfDue();
		return;
	}

	const Frame & color = color_queue_[best_color];
	const Frame & depth = depth_queue_[best_depth];
	const int64_t color_stamp = color.stamp_ns;
	const int64_t depth_stamp = depth.stamp_ns;
	if (color.image->width != depth.image->width || color.image->height != depth.image->height) {
		warnThrottled(
			WarnReason::Resolution,
			"Aligned RGBD resolution mismatch color " + std::to_string(color.image->width) + "x" +
				std::to_string(color.image->height) + " depth " + std::to_string(depth.image->width) +
				"x" + std::to_string(depth.image->height));
		eraseUpTo(color_queue_, color_stamp);
		eraseUpTo(depth_queue_, depth_stamp);
		publishIfDue();
		return;
	}
	if (!alignment_enabled_) {
		warnThrottled(
			WarnReason::AlignOff,
			"Aligned RGBD registration disabled, pair not published");
		eraseUpTo(color_queue_, color_stamp);
		eraseUpTo(depth_queue_, depth_stamp);
		publishIfDue();
		return;
	}

	pending_job_.color = color.image;
	pending_job_.depth = depth.image;
	pending_job_.camera_info = color.camera_info;
	pending_job_.color_stamp_ns = color_stamp;
	pending_job_.depth_stamp_ns = depth_stamp;
	pending_stamp_ns_ = std::max(color_stamp, depth_stamp);
	pending_valid_ = true;
	eraseUpTo(color_queue_, color_stamp);
	eraseUpTo(depth_queue_, depth_stamp);
	noteMatchInterval(pending_stamp_ns_);
	publishIfDue();
}

void AlignedRgbdPublisher::noteMatchInterval(int64_t stamp_ns)
{
	if (have_last_match_) {
		const int64_t dt = stamp_ns - last_match_stamp_ns_;
		if (dt > 5000000LL && dt < 200000000LL) {
			if (match_interval_ns_ == 0) {
				match_interval_ns_ = dt;
			} else {
				match_interval_ns_ = (match_interval_ns_ * 3 + dt) / 4;
			}
		}
	}
	last_match_stamp_ns_ = stamp_ns;
	have_last_match_ = true;
}

void AlignedRgbdPublisher::eraseUpTo(std::deque<Frame> & queue, int64_t stamp_ns)
{
	queue.erase(
		std::remove_if(
			queue.begin(), queue.end(),
			[stamp_ns](const Frame & frame) { return frame.stamp_ns <= stamp_ns; }),
		queue.end());
}

void AlignedRgbdPublisher::publishIfDue()
{
	if (!pending_valid_) {
		return;
	}
	if (last_pub_valid_) {
		const int64_t elapsed = pending_stamp_ns_ - last_pub_ns_;
		// 30 Hz 设备时间戳间隔大约 19–41 ms，两帧相加可能只有 59 ms，
		// 严格小于 1/15 s（66.7 ms）时会再等一帧，输出变成约 10 Hz。
		// 提前量不超过半个匹配间隔，这样仍按配置频率取最近的一对。
		const int64_t early_allow_ns = match_interval_ns_ / 2;
		if (elapsed + early_allow_ns < interval_ns_) {
			return;
		}
	}
	if (!publisher_ || publisher_->get_subscription_count() == 0) {
		pending_valid_ = false;
		return;
	}

	Job job = pending_job_;
	const int64_t stamp_ns = pending_stamp_ns_;
	pending_valid_ = false;
	last_pub_valid_ = true;
	last_pub_ns_ = stamp_ns;
	{
		std::lock_guard<std::mutex> lock(job_mutex_);
		job_ = std::move(job);
		job_valid_ = true;
	}
	job_cv_.notify_one();
}

void AlignedRgbdPublisher::checkStall()
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (stopped_ || !streaming_) {
		return;
	}
	expireFrames();
	const auto now = std::chrono::steady_clock::now();
	if (now - grace_start_ < kGrace) {
		return;
	}
	if (!has_last_color_ || now - last_color_arrival_ > kStallAge) {
		warnThrottled(WarnReason::ColorStall, "Aligned RGBD color stream stalled for more than 300 ms");
	}
	if (!has_last_depth_ || now - last_depth_arrival_ > kStallAge) {
		warnThrottled(WarnReason::DepthStall, "Aligned RGBD depth stream stalled for more than 300 ms");
	}
}

void AlignedRgbdPublisher::workerLoop()
{
	while (true) {
		Job job;
		{
			std::unique_lock<std::mutex> lock(job_mutex_);
			job_cv_.wait(lock, [this]() { return stop_worker_ || job_valid_; });
			if (stop_worker_) {
				return;
			}
			job = std::move(job_);
			job_valid_ = false;
		}
		publishJob(std::move(job));
	}
}

void AlignedRgbdPublisher::publishJob(Job job)
{
	if (!job.color || !job.depth || !publisher_ || publisher_->get_subscription_count() == 0) {
		return;
	}

	plug_interface::msg::AlignedRgbd message;
	const bool color_later = job.color_stamp_ns >= job.depth_stamp_ns;
	message.header.stamp = color_later ? job.color->header.stamp : job.depth->header.stamp;
	message.header.frame_id = job.color->header.frame_id;

	message.color.header = job.color->header;
	message.color.format = "jpeg";
	message.depth.header = job.depth->header;
	message.depth.format = "png";
	message.camera_info = job.camera_info;
	message.camera_info.header.stamp = job.color->header.stamp;
	message.camera_info.header.frame_id = job.color->header.frame_id;

	try {
		cv::Mat rgb(
			static_cast<int>(job.color->height),
			static_cast<int>(job.color->width),
			CV_8UC3,
			job.color->data.data(),
			job.color->step);
		cv::Mat bgr;
		cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
		const std::vector<int> jpeg_params = {cv::IMWRITE_JPEG_QUALITY, kJpegQuality};
		if (!cv::imencode(".jpg", bgr, message.color.data, jpeg_params)) {
			warnThrottled(WarnReason::EncodeColor, "Aligned RGBD color JPEG encode failed");
			return;
		}
	} catch (const cv::Exception & ex) {
		warnThrottled(
			WarnReason::EncodeColor,
			std::string("Aligned RGBD color JPEG encode failed: ") + ex.what());
		return;
	}

	try {
		cv::Mat depth(
			static_cast<int>(job.depth->height),
			static_cast<int>(job.depth->width),
			CV_16UC1,
			job.depth->data.data(),
			job.depth->step);
		const std::vector<int> png_params = {cv::IMWRITE_PNG_COMPRESSION, kPngCompression};
		if (!cv::imencode(".png", depth, message.depth.data, png_params)) {
			warnThrottled(WarnReason::EncodeDepth, "Aligned RGBD depth PNG encode failed");
			return;
		}
	} catch (const cv::Exception & ex) {
		warnThrottled(
			WarnReason::EncodeDepth,
			std::string("Aligned RGBD depth PNG encode failed: ") + ex.what());
		return;
	}

	publisher_->publish(message);
}

void AlignedRgbdPublisher::warnThrottled(WarnReason reason, const std::string & message)
{
	std::lock_guard<std::mutex> lock(warn_mutex_);
	const auto now = std::chrono::steady_clock::now();
	const int index = static_cast<int>(reason);
	if (warn_initialized_[index] && now - last_warn_[index] < kWarnPeriod) {
		return;
	}
	warn_initialized_[index] = true;
	last_warn_[index] = now;
	RCLCPP_WARN(logger_, "%s", message.c_str());
}

}
