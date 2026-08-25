// Copyright 2026 Elijah Potter
// Licensed under the Apache License, Version 2.0

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "safety_supervisor/safety_supervisor.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<safety_supervisor::SafetySupervisor>());
  rclcpp::shutdown();
  return 0;
}
