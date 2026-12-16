// Copyright (c) 2025 BrainCo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "brainco_hand_driver/canfd_session.hpp"

#include "brainco_hand_driver/logger_macros.hpp"

namespace brainco_hand_driver
{

CanfdSession::CanfdSession(BraincoHandApi::DriverConfig & config) : SessionBase(config) {}

CanfdSession::~CanfdSession() { close(); }

bool CanfdSession::open()
{
  close();

  const auto & canfd = config_.canfd;
  if (::init_socketcan_canfd(canfd.interface.c_str()) != 0)
  {
    BRAINCO_HAND_LOG_ERROR("Cannot open SocketCAN interface %s", canfd.interface.c_str());
    return false;
  }

  handle_.reset(::init_device_handler(STARK_PROTOCOL_TYPE_CAN_FD, canfd.master_id));
  if (!handle_)
  {
    BRAINCO_HAND_LOG_ERROR("init_device_handler failed");
    ::close_socketcan();
    return false;
  }
  set_handler(handle_.get());
  return true;
}

void CanfdSession::close()
{
  if (!handle_)
  {
    return;
  }
  clear_handler();
  handle_.reset();
  ::close_socketcan();
}

bool CanfdSession::is_open() const { return static_cast<bool>(handle_); }

std::optional<BraincoHandApi::ConnectionInfo> CanfdSession::connection_info() const
{
  return std::nullopt;
}

}  // namespace brainco_hand_driver
