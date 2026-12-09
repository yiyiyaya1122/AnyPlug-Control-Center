#include <iconv.h>

#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include "MvCodeReaderCtrl.h"
#include "MvCodeReaderErrorDefine.h"
#include "MvCodeReaderParams.h"
#include "idmvs_camera/srv/read_code.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

constexpr size_t kMaxBcrLen = 512;

int Gb2312ToUtf8(char *src, size_t src_len, char *dst, size_t dst_len) {
  iconv_t cd = iconv_open("utf-8//IGNORE", "gb2312//IGNORE");
  if (cd == reinterpret_cast<iconv_t>(-1) || cd == nullptr) {
    return -2;
  }
  std::memset(dst, 0, dst_len);
  char *in = src;
  char *out = dst;
  size_t in_left = src_len;
  size_t out_left = dst_len;
  const int ret = (iconv(cd, &in, &in_left, &out, &out_left) == static_cast<size_t>(-1)) ? -1 : 0;
  iconv_close(cd);
  return ret;
}

std::string DecodeBarcode(const char *code, unsigned int nlen) {
  if (code == nullptr || nlen == 0 || code[0] == '\0') {
    return {};
  }
  const size_t src_len = strnlen(code, nlen);
  std::string src(code, src_len);
  char utf8[kMaxBcrLen] = {0};
  if (Gb2312ToUtf8(src.data(), src.size(), utf8, kMaxBcrLen) == 0 && utf8[0] != '\0') {
    return std::string(utf8);
  }
  return src;
}

}  // namespace

class IdmvsReaderNode : public rclcpp::Node {
 public:
  IdmvsReaderNode()
      : Node("idmvs_reader_node") {
    device_index_ = static_cast<int>(declare_parameter("device_index", 0));
    timeout_ms_ = static_cast<int>(declare_parameter("timeout_ms", 2000));
    use_software_trigger_ = declare_parameter("use_software_trigger", true);
    const auto service_name = declare_parameter("service_name", std::string("/idmvs/read_code"));

    if (!OpenDevice()) {
      RCLCPP_ERROR(get_logger(), "读码器未打开，服务仍可用，请求将返回失败");
    }

    srv_ = create_service<idmvs_camera::srv::ReadCode>(
        service_name,
        std::bind(&IdmvsReaderNode::OnReadCode, this, std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(get_logger(), "ReadCode 服务: %s", service_name.c_str());
  }

  ~IdmvsReaderNode() override { CloseDevice(); }

 private:
  bool OpenDevice() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (handle_ != nullptr) {
      return true;
    }

    MV_CODEREADER_DEVICE_INFO_LIST list{};
    const unsigned int layer = MV_CODEREADER_GIGE_DEVICE | MV_CODEREADER_USB_DEVICE;
    int nret = MV_CODEREADER_EnumDevices(&list, layer);
    if (nret != MV_CODEREADER_OK) {
      RCLCPP_ERROR(get_logger(), "枚举读码器失败 %#x", nret);
      return false;
    }
    if (list.nDeviceNum == 0) {
      RCLCPP_ERROR(get_logger(), "未发现读码器");
      return false;
    }
    if (device_index_ < 0 || static_cast<unsigned int>(device_index_) >= list.nDeviceNum) {
      RCLCPP_ERROR(get_logger(), "device_index=%d 超出范围 (共 %u 台)", device_index_, list.nDeviceNum);
      return false;
    }

    nret = MV_CODEREADER_CreateHandle(&handle_, list.pDeviceInfo[device_index_]);
    if (nret != MV_CODEREADER_OK) {
      RCLCPP_ERROR(get_logger(), "CreateHandle 失败 %#x", nret);
      handle_ = nullptr;
      return false;
    }
    nret = MV_CODEREADER_OpenDevice(handle_);
    if (nret != MV_CODEREADER_OK) {
      RCLCPP_ERROR(get_logger(), "OpenDevice 失败 %#x", nret);
      MV_CODEREADER_DestroyHandle(handle_);
      handle_ = nullptr;
      return false;
    }

    if (use_software_trigger_) {
      MV_CODEREADER_SetEnumValue(handle_, "TriggerMode", MV_CODEREADER_TRIGGER_MODE_ON);
      MV_CODEREADER_SetEnumValue(handle_, "TriggerSource", MV_CODEREADER_TRIGGER_SOURCE_SOFTWARE);
    } else {
      MV_CODEREADER_SetEnumValue(handle_, "TriggerMode", MV_CODEREADER_TRIGGER_MODE_OFF);
    }

    nret = MV_CODEREADER_StartGrabbing(handle_);
    if (nret != MV_CODEREADER_OK) {
      RCLCPP_ERROR(get_logger(), "StartGrabbing 失败 %#x", nret);
      MV_CODEREADER_CloseDevice(handle_);
      MV_CODEREADER_DestroyHandle(handle_);
      handle_ = nullptr;
      return false;
    }
    grabbing_ = true;
    RCLCPP_INFO(get_logger(), "读码器已打开 index=%d software_trigger=%s", device_index_,
                use_software_trigger_ ? "true" : "false");
    return true;
  }

  void CloseDevice() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (handle_ == nullptr) {
      return;
    }
    if (grabbing_) {
      MV_CODEREADER_StopGrabbing(handle_);
      grabbing_ = false;
    }
    MV_CODEREADER_CloseDevice(handle_);
    MV_CODEREADER_DestroyHandle(handle_);
    handle_ = nullptr;
  }

  void OnReadCode(const std::shared_ptr<idmvs_camera::srv::ReadCode::Request> request,
                  std::shared_ptr<idmvs_camera::srv::ReadCode::Response> response) {
    if (!OpenDevice()) {
      response->success = false;
      response->message = "读码器未连接";
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    int timeout = request->timeout_ms > 0 ? request->timeout_ms : timeout_ms_;
    if (timeout <= 0) {
      timeout = 2000;
    }

    if (use_software_trigger_) {
      const int trig = MV_CODEREADER_SetCommandValue(handle_, "TriggerSoftware");
      if (trig != MV_CODEREADER_OK) {
        RCLCPP_WARN(get_logger(), "TriggerSoftware 失败 %#x，继续取帧", trig);
      }
    }

    MV_CODEREADER_IMAGE_OUT_INFO_EX2 info{};
    unsigned char *data = nullptr;
    const int nret = MV_CODEREADER_GetOneFrameTimeoutEx2(handle_, &data, &info, static_cast<unsigned int>(timeout));
    if (nret != MV_CODEREADER_OK) {
      response->success = false;
      response->message = "未读到码 timeout=" + std::to_string(timeout) + " ret=" + std::to_string(nret);
      return;
    }

    std::vector<std::string> codes;
    if (info.pstCodeListEx != nullptr) {
      const auto *bcr = info.pstCodeListEx;
      for (unsigned int i = 0; i < bcr->nCodeNum; ++i) {
        const unsigned int nlen = bcr->stBcrInfoEx[i].nLen > 0
                                      ? bcr->stBcrInfoEx[i].nLen
                                      : static_cast<unsigned int>(sizeof(bcr->stBcrInfoEx[i].chCode));
        const std::string text = DecodeBarcode(bcr->stBcrInfoEx[i].chCode, nlen);
        if (!text.empty()) {
          codes.push_back(text);
        }
      }
    }

    response->code_count = static_cast<int32_t>(codes.size());
    if (codes.empty()) {
      response->success = false;
      response->message = "图像已获取但未解码到条码";
      return;
    }
    response->success = true;
    response->barcode = codes.front();
    response->message = "ok";
    RCLCPP_INFO(get_logger(), "扫码成功 count=%zu sn=%s", codes.size(), response->barcode.c_str());
  }

  rclcpp::Service<idmvs_camera::srv::ReadCode>::SharedPtr srv_;
  std::mutex mutex_;
  void *handle_{nullptr};
  bool grabbing_{false};
  int device_index_{0};
  int timeout_ms_{2000};
  bool use_software_trigger_{true};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<IdmvsReaderNode>());
  rclcpp::shutdown();
  return 0;
}
