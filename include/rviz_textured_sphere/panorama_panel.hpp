#ifndef RVIZ_TEXTURED_SPHERE__PANORAMA_PANEL_HPP_
#define RVIZ_TEXTURED_SPHERE__PANORAMA_PANEL_HPP_

#include <QImage>
#include <QPoint>
#include <QWidget>
#include <array>
#include <memory>
#include <mutex>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

class QLineEdit;
class QContextMenuEvent;

namespace rviz_textured_sphere
{
struct PanoramaImageState;
class PanoramaCanvas : public QWidget
{
  Q_OBJECT
public:
  explicit PanoramaCanvas(QWidget * parent = nullptr);
  void setImage(const QImage & image);
  void resetView();

protected:
  void paintEvent(QPaintEvent *) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;
  void mouseDoubleClickEvent(QMouseEvent *) override;
  void resizeEvent(QResizeEvent *) override;
  void contextMenuEvent(QContextMenuEvent * event) override;

private:
  void renderPerspective();
Q_SIGNALS:
  void perspectiveReady(const QImage & image);
private:
  QImage image_;
  QImage perspective_;
  std::vector<QPoint> source_points_;
  QPoint last_mouse_;
  std::array<double, 3> forward_{{1.0, 0.0, 0.0}};
  std::array<double, 3> right_{{0.0, 1.0, 0.0}};
  std::array<double, 3> up_{{0.0, 0.0, 1.0}};
  double horizontal_fov_{90.0};
  double brightness_{0.0};
  double contrast_{1.0};
  double gamma_{1.0};
  bool dragging_{false};
  bool rolling_{false};
  bool projection_dirty_{true};
  bool mapping_dirty_{true};
};

class PanoramaPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit PanoramaPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void subscribe();
  void displayPendingImage();
  void publishSelectedImage(const QImage & image);

private:
  void imageCallback(sensor_msgs::msg::Image::ConstSharedPtr message);
  QLineEdit * topic_edit_;
  PanoramaCanvas * canvas_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr selected_view_publisher_;
  std::shared_ptr<PanoramaImageState> image_state_;
};
}  // namespace rviz_textured_sphere
#endif
