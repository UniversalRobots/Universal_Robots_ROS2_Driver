// Copyright 2024, Universal Robots A/S
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the {copyright_holder} nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gmock/gmock.h>
#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

class TestLoadFreedriveModeController : public ::testing::Test
{
protected:
  void SetUp() override
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    cm_ = std::make_unique<controller_manager::ControllerManager>(
        executor_, ros2_control_test_assets::minimal_robot_urdf, true, "test_controller_manager");

<<<<<<< HEAD
  controller_manager::ControllerManager cm(
      std::make_unique<hardware_interface::ResourceManager>(ros2_control_test_assets::minimal_robot_urdf), executor,
      "test_controller_manager");
=======
    const std::string test_file_path = std::string{ TEST_FILES_DIRECTORY } + "/freedrive_mode_controller_params.yaml";
    cm_->set_parameter({ CONTROLLER_NAME + ".params_file", test_file_path });
    cm_->set_parameter({ CONTROLLER_NAME + ".type", "ur_controllers/FreedriveModeController" });
  }
>>>>>>> a7557f6 (Fix hang and crash when the freedrive mode controller is cleaned up or destroyed (#2123))

  const std::string CONTROLLER_NAME = "test_freedrive_mode_controller";
  std::shared_ptr<rclcpp::Executor> executor_;
  std::unique_ptr<controller_manager::ControllerManager> cm_;
};

TEST_F(TestLoadFreedriveModeController, load_controller)
{
  ASSERT_NE(cm_->load_controller(CONTROLLER_NAME), nullptr);
}

// Unloading an inactive controller runs on_cleanup(), which must stop the logging thread
// started in on_configure() instead of blocking forever.
TEST_F(TestLoadFreedriveModeController, configured_controller_can_be_unloaded)
{
  ASSERT_NE(cm_->load_controller(CONTROLLER_NAME), nullptr);
  ASSERT_EQ(cm_->configure_controller(CONTROLLER_NAME), controller_interface::return_type::OK);
  EXPECT_EQ(cm_->unload_controller(CONTROLLER_NAME), controller_interface::return_type::OK);
}

// The controller manager destroys controllers without on_cleanup(). A still joinable logging
// thread would call std::terminate().
TEST_F(TestLoadFreedriveModeController, configured_controller_can_be_destroyed)
{
  ASSERT_NE(cm_->load_controller(CONTROLLER_NAME), nullptr);
  ASSERT_EQ(cm_->configure_controller(CONTROLLER_NAME), controller_interface::return_type::OK);
  cm_.reset();
}

int main(int argc, char* argv[])
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);

  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();

  return result;
}
