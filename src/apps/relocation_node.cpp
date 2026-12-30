#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper;
  auto lio = std::make_shared<SuperLIOReLoc>();
  try {
    data_wrapper = std::make_shared<ROSWrapper>();
    lio->setROSWrapper(data_wrapper);
    lio->init();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("superlio_localization"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  const bool print_location_cost = data_wrapper->declare_parameter<bool>("publish.print_location_cost", false);
  auto timer = data_wrapper->create_wall_timer(
      std::chrono::milliseconds(2),
      [lio, print_location_cost]()
      {
        if (!print_location_cost)
        {
          lio->process();
          return;
        }
        Timer2 timer;
        if (lio->process())
        {
          LOG_INFO("location cost time = %.2lf ms", timer.elapsedLast());
        }
      },
      data_wrapper->getSensorCallbackGroup());

  rclcpp::spin(data_wrapper);

  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
