#include "rviz_textured_sphere/panorama_panel.hpp"

#include <QHBoxLayout>
#include <QContextMenuEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidgetAction>
#include <array>
#include <algorithm>
#include <cmath>
#include <functional>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace rviz_textured_sphere
{
struct PanoramaImageState
{
  std::mutex mutex;
  QImage pending_image;
};

PanoramaCanvas::PanoramaCanvas(QWidget * parent) : QWidget(parent)
{
  setMinimumSize(800, 450);
  setMouseTracking(true);
  setCursor(Qt::OpenHandCursor);
  setStyleSheet("background:#17191c;");
}

void PanoramaCanvas::setImage(const QImage & image)
{
  const bool first = image_.isNull();
  if (image_.size() != image.size()) mapping_dirty_ = true;
  image_ = image;
  projection_dirty_ = true;
  if (first) resetView(); else update();
}

void PanoramaCanvas::resetView()
{
  forward_ = {{1.0, 0.0, 0.0}};
  right_ = {{0.0, 1.0, 0.0}};
  up_ = {{0.0, 0.0, 1.0}};
  horizontal_fov_ = 90.0;
  projection_dirty_ = true;
  mapping_dirty_ = true;
  update();
}

void PanoramaCanvas::renderPerspective()
{
  if (image_.isNull() || width() <= 0 || height() <= 0) return;
  // Limit the internal projection resolution. QPainter scales it to the panel;
  // this keeps interaction responsive with large RViz windows.
  // The FPS-first UDP panorama is 640 pixels wide. Rendering more samples
  // cannot add detail and only increases per-frame projection cost.
  const double scale = std::min(1.0, 640.0 / std::max(1, width()));
  const int output_width = std::max(1, static_cast<int>(width() * scale));
  const int output_height = std::max(1, static_cast<int>(height() * scale));
  if (perspective_.size() != QSize(output_width, output_height)) {
    perspective_ = QImage(output_width, output_height, QImage::Format_RGB888);
    mapping_dirty_ = true;
  }

  constexpr double pi = 3.14159265358979323846;
  const double tangent = std::tan(horizontal_fov_ * pi / 360.0);
  const double aspect = output_width / static_cast<double>(output_height);
  const double fx = forward_[0], fy = forward_[1], fz = forward_[2];
  const double rx = right_[0], ry = right_[1], rz = right_[2];
  const double ux = up_[0], uy = up_[1], uz = up_[2];

  if (mapping_dirty_) {
    source_points_.resize(static_cast<size_t>(output_width) * output_height);
    for (int row = 0; row < output_height; ++row) {
      const double up = (1.0 - 2.0 * (row + 0.5) / output_height) * tangent / aspect;
      for (int col = 0; col < output_width; ++col) {
        const double right = (2.0 * (col + 0.5) / output_width - 1.0) * tangent;
        const double dx = fx + right * rx + up * ux;
        const double dy = fy + right * ry + up * uy;
        const double dz = fz + right * rz + up * uz;
        const double norm = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double longitude = std::atan2(dy, dx);
        const double latitude = std::asin(std::clamp(dz / norm, -1.0, 1.0));
        int source_x = static_cast<int>((longitude + pi) / (2.0 * pi) * image_.width());
        int source_y = static_cast<int>((pi * 0.5 - latitude) / pi * image_.height());
        source_x = (source_x % image_.width() + image_.width()) % image_.width();
        source_y = std::clamp(source_y, 0, image_.height() - 1);
        source_points_[static_cast<size_t>(row) * output_width + col] =
          QPoint(source_x, source_y);
      }
    }
    mapping_dirty_ = false;
  }
  const bool neutral_tone = brightness_ == 0.0 && contrast_ == 1.0 && gamma_ == 1.0;
  std::array<uchar, 256> tone{};
  if (!neutral_tone) {
    for (int value = 0; value < 256; ++value) {
      double adjusted = ((value / 255.0 - 0.5) * contrast_ + 0.5) + brightness_ / 255.0;
      adjusted = std::clamp(adjusted, 0.0, 1.0);
      adjusted = std::pow(adjusted, 1.0 / gamma_);
      tone[value] = static_cast<uchar>(std::clamp(std::lround(adjusted * 255.0), 0L, 255L));
    }
  }
  for (int row = 0; row < output_height; ++row) {
    auto * destination = perspective_.scanLine(row);
    for (int col = 0; col < output_width; ++col) {
      const QPoint & source = source_points_[static_cast<size_t>(row) * output_width + col];
      const QRgb pixel = image_.pixel(source.x(), source.y());
      destination[col * 3] = neutral_tone ? qRed(pixel) : tone[qRed(pixel)];
      destination[col * 3 + 1] = neutral_tone ? qGreen(pixel) : tone[qGreen(pixel)];
      destination[col * 3 + 2] = neutral_tone ? qBlue(pixel) : tone[qBlue(pixel)];
    }
  }
  projection_dirty_ = false;
  Q_EMIT perspectiveReady(perspective_);
}

void PanoramaCanvas::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.fillRect(rect(), QColor(23, 25, 28));
  if (image_.isNull()) {
    painter.setPen(Qt::lightGray);
    painter.drawText(rect(), Qt::AlignCenter, "Waiting for /camera360/image_raw");
    return;
  }
  if (projection_dirty_) renderPerspective();
  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);
  painter.drawImage(rect(), perspective_);
  painter.setPen(QColor(255, 255, 255, 150));
  constexpr double rad_to_deg = 180.0 / 3.14159265358979323846;
  const double yaw = std::atan2(forward_[1], forward_[0]) * rad_to_deg;
  const double pitch = std::asin(std::clamp(forward_[2], -1.0, 1.0)) * rad_to_deg;
  painter.drawText(10, 20, QString("yaw %1  pitch %2  FOV %3 deg")
    .arg(yaw, 0, 'f', 1).arg(pitch, 0, 'f', 1).arg(horizontal_fov_, 0, 'f', 0));
}

void PanoramaCanvas::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {
    dragging_ = true; last_mouse_ = event->pos(); setCursor(Qt::ClosedHandCursor);
  } else if (event->button() == Qt::MiddleButton) {
    rolling_ = true; last_mouse_ = event->pos(); setCursor(Qt::SizeHorCursor);
  }
}

void PanoramaCanvas::mouseMoveEvent(QMouseEvent * event)
{
  if (!dragging_ && !rolling_) return;
  const QPoint delta = event->pos() - last_mouse_;
  constexpr double deg_to_rad = 3.14159265358979323846 / 180.0;
  const double radians_per_pixel =
    horizontal_fov_ * deg_to_rad / std::max(1, width());

  if (rolling_) {
    // Middle-button horizontal drag rotates the image around the current
    // viewing direction. Vertical motion is intentionally ignored.
    const double angle = delta.x() * radians_per_pixel;
    const double cosine = std::cos(angle), sine = std::sin(angle);
    const auto old_right = right_;
    const auto old_up = up_;
    for (int axis = 0; axis < 3; ++axis) {
      right_[axis] = cosine * old_right[axis] + sine * old_up[axis];
      up_[axis] = -sine * old_right[axis] + cosine * old_up[axis];
    }
    last_mouse_ = event->pos();
    projection_dirty_ = true;
    mapping_dirty_ = true;
    update();
    return;
  }

  // Horizontal motion rotates around the current screen-up vector.  This
  // remains a horizontal pan at the poles instead of degenerating into roll.
  const double horizontal = -delta.x() * radians_per_pixel;
  const double ch = std::cos(horizontal), sh = std::sin(horizontal);
  const auto old_forward = forward_;
  const auto old_right = right_;
  for (int axis = 0; axis < 3; ++axis) {
    forward_[axis] = ch * old_forward[axis] + sh * old_right[axis];
    right_[axis] = -sh * old_forward[axis] + ch * old_right[axis];
  }

  // Grab-style vertical motion: dragging the image down looks upward.
  const double vertical = delta.y() * radians_per_pixel;
  const double cv = std::cos(vertical), sv = std::sin(vertical);
  const auto horizontal_forward = forward_;
  const auto old_up = up_;
  for (int axis = 0; axis < 3; ++axis) {
    forward_[axis] = cv * horizontal_forward[axis] + sv * old_up[axis];
    up_[axis] = -sv * horizontal_forward[axis] + cv * old_up[axis];
  }
  last_mouse_ = event->pos();
  projection_dirty_ = true;
  mapping_dirty_ = true;
  update();
}

void PanoramaCanvas::mouseReleaseEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {
    dragging_ = false; setCursor(Qt::OpenHandCursor);
  } else if (event->button() == Qt::MiddleButton) {
    rolling_ = false; setCursor(Qt::OpenHandCursor);
  }
}

void PanoramaCanvas::wheelEvent(QWheelEvent * event)
{
  horizontal_fov_ = std::clamp(
    horizontal_fov_ * std::pow(0.999, event->angleDelta().y()), 20.0, 130.0);
  projection_dirty_ = true;
  mapping_dirty_ = true;
  update();
  event->accept();
}

void PanoramaCanvas::mouseDoubleClickEvent(QMouseEvent *) {resetView();}

void PanoramaCanvas::resizeEvent(QResizeEvent *)
{
  projection_dirty_ = true;
  mapping_dirty_ = true;
}

void PanoramaCanvas::contextMenuEvent(QContextMenuEvent * event)
{
  QMenu menu(this);
  auto add_slider = [this, &menu](
      const QString & label, int minimum, int maximum, int value,
      const std::function<void(int)> & apply) {
      auto * container = new QWidget(&menu);
      auto * layout = new QVBoxLayout(container);
      layout->setContentsMargins(10, 4, 10, 4);
      auto * title = new QLabel(label, container);
      auto * slider = new QSlider(Qt::Horizontal, container);
      slider->setRange(minimum, maximum);
      slider->setValue(value);
      slider->setMinimumWidth(240);
      layout->addWidget(title);
      layout->addWidget(slider);
      auto * action = new QWidgetAction(&menu);
      action->setDefaultWidget(container);
      menu.addAction(action);
      connect(slider, &QSlider::valueChanged, this, [this, apply](int new_value) {
        apply(new_value);
        projection_dirty_ = true;
        update();
      });
    };
  add_slider("Brightness / 明度", -100, 100, static_cast<int>(brightness_),
    [this](int value) {brightness_ = value;});
  add_slider("Contrast / コントラスト", 25, 300, static_cast<int>(contrast_ * 100.0),
    [this](int value) {contrast_ = value / 100.0;});
  add_slider("Gamma / ガンマ", 25, 300, static_cast<int>(gamma_ * 100.0),
    [this](int value) {gamma_ = value / 100.0;});
  menu.addSeparator();
  QAction * reset = menu.addAction("Reset image adjustment / 画像調整をリセット");
  connect(reset, &QAction::triggered, this, [this]() {
    brightness_ = 0.0;
    contrast_ = 1.0;
    gamma_ = 1.0;
    projection_dirty_ = true;
    update();
  });
  menu.exec(event->globalPos());
}

PanoramaPanel::PanoramaPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  setMinimumSize(900, 540);
  image_state_ = std::make_shared<PanoramaImageState>();
  topic_edit_ = new QLineEdit("/camera360/image_raw", this);
  auto * apply = new QPushButton("Subscribe", this);
  canvas_ = new PanoramaCanvas(this);
  auto * controls = new QHBoxLayout;
  controls->addWidget(new QLabel("Topic:", this));
  controls->addWidget(topic_edit_, 1);
  controls->addWidget(apply);
  auto * layout = new QVBoxLayout(this);
  layout->addLayout(controls);
  layout->addWidget(canvas_, 1);
  connect(apply, &QPushButton::clicked, this, &PanoramaPanel::subscribe);
  connect(topic_edit_, &QLineEdit::returnPressed, this, &PanoramaPanel::subscribe);
  connect(canvas_, &PanoramaCanvas::perspectiveReady,
          this, &PanoramaPanel::publishSelectedImage);
}

void PanoramaPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  selected_view_publisher_ = node_->create_publisher<sensor_msgs::msg::Image>(
    "/camera360/selected_view", rclcpp::SensorDataQoS());
  auto * timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &PanoramaPanel::displayPendingImage);
  timer->start(33);
  subscribe();
}

void PanoramaPanel::subscribe()
{
  subscription_.reset();
  compressed_subscription_.reset();
  if (!node_ || topic_edit_->text().isEmpty()) return;
  const auto state = image_state_;
  const auto logger = node_->get_logger();
  subscription_ = node_->create_subscription<sensor_msgs::msg::Image>(
    topic_edit_->text().toStdString(), rclcpp::SensorDataQoS(),
    [state, logger](sensor_msgs::msg::Image::ConstSharedPtr message) {
      try {
        auto cv = cv_bridge::toCvShare(message, "rgb8");
        QImage image(cv->image.data, cv->image.cols, cv->image.rows,
                     static_cast<int>(cv->image.step), QImage::Format_RGB888);
        std::lock_guard<std::mutex> lock(state->mutex);
        state->pending_image = image.copy();
      } catch (const cv_bridge::Exception & error) {
        RCLCPP_WARN(logger, "Cannot display panorama: %s", error.what());
      }
    });
  compressed_subscription_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    topic_edit_->text().toStdString() + "/compressed", rclcpp::SensorDataQoS(),
    [state, logger](sensor_msgs::msg::CompressedImage::ConstSharedPtr message) {
      cv::Mat encoded(1, static_cast<int>(message->data.size()), CV_8UC1,
                      const_cast<unsigned char *>(message->data.data()));
      cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
      QImage image;
      if (!decoded.empty()) {
        cv::cvtColor(decoded, decoded, cv::COLOR_BGR2RGB);
        image = QImage(decoded.data, decoded.cols, decoded.rows,
                       static_cast<int>(decoded.step), QImage::Format_RGB888).copy();
      }
      if (image.isNull()) {
        RCLCPP_WARN(logger, "Cannot decode compressed panorama");
        return;
      }
      image = image.convertToFormat(QImage::Format_RGB888);
      std::lock_guard<std::mutex> lock(state->mutex);
      state->pending_image = image;
    });
  Q_EMIT configChanged();
}

void PanoramaPanel::imageCallback(sensor_msgs::msg::Image::ConstSharedPtr message)
{
  (void)message;
}

void PanoramaPanel::displayPendingImage()
{
  QImage image;
  {
    std::lock_guard<std::mutex> lock(image_state_->mutex);
    if (image_state_->pending_image.isNull()) return;
    image = image_state_->pending_image;
    image_state_->pending_image = QImage();
  }
  canvas_->setImage(image);
}

void PanoramaPanel::publishSelectedImage(const QImage & image)
{
  if (!selected_view_publisher_ || image.isNull()) return;
  sensor_msgs::msg::Image message;
  message.header.stamp = node_->now();
  message.header.frame_id = "base_link";
  message.height = static_cast<uint32_t>(image.height());
  message.width = static_cast<uint32_t>(image.width());
  message.encoding = "rgb8";
  message.is_bigendian = false;
  message.step = static_cast<sensor_msgs::msg::Image::_step_type>(image.bytesPerLine());
  const auto size = static_cast<size_t>(image.bytesPerLine()) * image.height();
  message.data.assign(image.constBits(), image.constBits() + size);
  selected_view_publisher_->publish(message);
}

void PanoramaPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("topic", topic_edit_->text());
}

void PanoramaPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString topic;
  if (config.mapGetString("topic", &topic)) topic_edit_->setText(topic);
}
}  // namespace rviz_textured_sphere

PLUGINLIB_EXPORT_CLASS(rviz_textured_sphere::PanoramaPanel, rviz_common::Panel)
