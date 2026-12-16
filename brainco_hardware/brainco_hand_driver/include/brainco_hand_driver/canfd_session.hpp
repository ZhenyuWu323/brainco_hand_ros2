#pragma once

#include "brainco_hand_driver/transport_session_base.hpp"
#include "stark-sdk.h"

#include <memory>
#include <optional>

namespace brainco_hand_driver
{

/// The hand on a SocketCAN interface that is already up as CAN FD. One session per process: the SDK
/// holds one SocketCAN socket.
class CanfdSession final : public SessionBase
{
public:
  explicit CanfdSession(BraincoHandApi::DriverConfig & config);
  ~CanfdSession() override;

  bool open() override;
  void close() override;
  [[nodiscard]] bool is_open() const override;
  [[nodiscard]] std::optional<BraincoHandApi::ConnectionInfo> connection_info() const override;

private:
  struct CanfdHandleDeleter
  {
    void operator()(DeviceHandler * handle) const
    {
      ::close_device_handler(handle, STARK_PROTOCOL_TYPE_CAN_FD);
    }
  };
  using CanfdHandlePtr = std::unique_ptr<DeviceHandler, CanfdHandleDeleter>;

  CanfdHandlePtr handle_;
};

}  // namespace brainco_hand_driver
