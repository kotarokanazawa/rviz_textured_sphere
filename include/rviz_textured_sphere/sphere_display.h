#ifndef RVIZ_TEXTURED_SPHERE__SPHERE_DISPLAY_H_
#define RVIZ_TEXTURED_SPHERE__SPHERE_DISPLAY_H_
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display.hpp"
#include "sensor_msgs/msg/image.hpp"
namespace rviz_common {namespace properties {class FloatProperty;class RosTopicProperty;class TfFrameProperty;}}
namespace rviz_default_plugins {namespace displays {class ROSImageTexture;}}
namespace rviz_rendering {class Shape;}
namespace rviz_textured_sphere {
class SphereDisplay:public rviz_common::Display{
 Q_OBJECT
public:SphereDisplay();~SphereDisplay() override;
 void onInitialize() override;void update(float wall_dt,float ros_dt) override;void reset() override;
protected:void onEnable() override;void onDisable() override;
private Q_SLOTS:void updateTopic();void updateRadius();
private:void subscribe();void unsubscribe();void processImage(sensor_msgs::msg::Image::ConstSharedPtr msg);
 rviz_common::properties::RosTopicProperty*topic_property_;rviz_common::properties::TfFrameProperty*frame_property_;rviz_common::properties::FloatProperty*radius_property_;
 std::unique_ptr<rviz_rendering::Shape>sphere_;std::unique_ptr<rviz_default_plugins::displays::ROSImageTexture>texture_;rclcpp::Node::SharedPtr node_;rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
};}
#endif
