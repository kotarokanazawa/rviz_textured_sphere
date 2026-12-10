#include "rviz_textured_sphere/sphere_display.h"
#include <OgreMaterial.h>
#include <OgreTechnique.h>
#include <OgreSceneNode.h>
#include <OgreTextureUnitState.h>
#include <pluginlib/class_list_macros.hpp>
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/ros_topic_property.hpp"
#include "rviz_common/properties/tf_frame_property.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_default_plugins/displays/image/ros_image_texture.hpp"
#include "rviz_rendering/objects/shape.hpp"
namespace rviz_textured_sphere{
SphereDisplay::SphereDisplay(){topic_property_=new rviz_common::properties::RosTopicProperty("Image Topic","/camera/image_raw","sensor_msgs/msg/Image","Image used as the sphere texture",this,SLOT(updateTopic()));frame_property_=new rviz_common::properties::TfFrameProperty("Reference Frame",rviz_common::properties::TfFrameProperty::FIXED_FRAME_STRING,"Sphere reference frame",this);radius_property_=new rviz_common::properties::FloatProperty("Radius",1.0,"Sphere radius",this,SLOT(updateRadius()));radius_property_->setMin(0.01);}
SphereDisplay::~SphereDisplay(){unsubscribe();sphere_.reset();texture_.reset();}
void SphereDisplay::onInitialize(){Display::onInitialize();auto abstraction=context_->getRosNodeAbstraction();topic_property_->initialize(abstraction);frame_property_->setFrameManager(context_->getFrameManager());node_=abstraction.lock()->get_raw_node();texture_=std::make_unique<rviz_default_plugins::displays::ROSImageTexture>();sphere_=std::make_unique<rviz_rendering::Shape>(rviz_rendering::Shape::Sphere,context_->getSceneManager(),scene_node_);auto material=sphere_->getMaterial();auto pass=material->getTechnique(0)->getPass(0);pass->removeAllTextureUnitStates();pass->createTextureUnitState(texture_->getName());material->setCullingMode(Ogre::CULL_NONE);updateRadius();subscribe();}
void SphereDisplay::subscribe(){if(!isEnabled()||!node_||topic_property_->isEmpty())return;subscription_=node_->create_subscription<sensor_msgs::msg::Image>(topic_property_->getTopicStd(),rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::Image::ConstSharedPtr m){processImage(m);});}
void SphereDisplay::unsubscribe(){subscription_.reset();}
void SphereDisplay::processImage(sensor_msgs::msg::Image::ConstSharedPtr msg){texture_->addMessage(msg);}
void SphereDisplay::updateTopic(){unsubscribe();subscribe();}
void SphereDisplay::updateRadius(){if(sphere_){float d=2.0f*radius_property_->getFloat();sphere_->setScale(Ogre::Vector3(d,d,d));}}
void SphereDisplay::update(float,float){if(texture_)try{texture_->update();}catch(const std::exception&e){setStatus(rviz_common::properties::StatusProperty::Error,"Image",e.what());}Ogre::Vector3 p;Ogre::Quaternion q;if(context_->getFrameManager()->getTransform(frame_property_->getFrameStd(),rclcpp::Time(0),p,q)){scene_node_->setPosition(p);scene_node_->setOrientation(q);setStatus(rviz_common::properties::StatusProperty::Ok,"Transform","OK");}else setStatus(rviz_common::properties::StatusProperty::Warn,"Transform","Transform unavailable");}
void SphereDisplay::reset(){Display::reset();if(texture_)texture_->clear();}
void SphereDisplay::onEnable(){if(sphere_)sphere_->getRootNode()->setVisible(true);subscribe();}
void SphereDisplay::onDisable(){unsubscribe();if(sphere_)sphere_->getRootNode()->setVisible(false);}
}
PLUGINLIB_EXPORT_CLASS(rviz_textured_sphere::SphereDisplay,rviz_common::Display)
