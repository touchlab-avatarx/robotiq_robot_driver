// Copyright (c) 2022 Touchlab Limited. All Rights Reserved
// Unauthorized copying or modifications of this file, via any medium is strictly prohibited.

#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <controller_manager/controller_manager.hpp>


int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<rclcpp::Executor> executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  auto controller_manager = std::make_shared<controller_manager::ControllerManager>(executor, "controller_manager");

  std::thread main_loop([controller_manager]()
    {
        auto rate = rclcpp::Rate(controller_manager->get_update_rate());
        const rclcpp::Duration dt = rclcpp::Duration::from_seconds(1.0 / controller_manager->get_update_rate());

        while (rclcpp::ok())
        {
          controller_manager->read(controller_manager->now(), dt);
          controller_manager->update(controller_manager->now(), dt);
          controller_manager->write(controller_manager->now(), dt);
          rate.sleep();
        }
    });

  executor->add_node(controller_manager);
  executor->spin();
  main_loop.join();
  rclcpp::shutdown();
  return 0;
}
