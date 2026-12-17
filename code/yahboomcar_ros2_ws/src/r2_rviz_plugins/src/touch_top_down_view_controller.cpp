#include <pluginlib/class_list_macros.hpp>
#include "r2_rviz_plugins/touch_top_down_view_controller.hpp"

#include <cmath>

#include <QWidget>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/display_context.hpp>

namespace r2_rviz_plugins
{

namespace
{
// Below this distance (px) from the view centre the swept angle is too noisy to use.
constexpr double kMinRadiusPx = 20.0;
}  // namespace

void TouchTopDownViewController::handleMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // 2026-12-17 10:30 user request: a one-finger drag (= left-button drag) turns the map; moving the
  // map is done with the arrow buttons of the R2 operator app (middle-button drag via xdotool).
  // TopDownOrtho turns the map by the horizontal mouse movement only, so the map turned differently
  // from the finger (user, 09:57). Here the map turns by the angle the finger sweeps around the
  // centre of the view, in the same direction as the finger.
  const bool left_turn = event.left() && !event.shift() && !event.middle() && !event.right();
  if (!left_turn) {
    // middle drag, Shift + left drag: move; right drag, wheel: zoom (standard TopDownOrtho).
    FixedOrientationOrthoViewController::handleMouseEvent(event);
    return;
  }

  setStatus("<b>Left-Click:</b> Rotate (follows the finger around the view centre).  "
            "<b>Middle-Click:</b> Move X/Y.  <b>Right-Click:</b> Zoom.");
  setCursor(Rotate2D);

  if (event.type == QEvent::MouseButtonPress) {
    turning_ = true;
    skipped_moves_ = 0;
  } else if (event.type == QEvent::MouseButtonRelease) {
    if (skipped_moves_ > 0) {
      RCLCPP_INFO(
        rclcpp::get_logger("r2_rviz_plugins"),
        "TouchTopDown: %d rotate move(s) ignored because the pointer was within %.0f px of the "
        "view centre",
        skipped_moves_, kMinRadiusPx);
    }
    turning_ = false;
  } else if (turning_ && event.type == QEvent::MouseMove && event.panel != nullptr) {
    const double cx = event.panel->width() / 2.0;
    const double cy = event.panel->height() / 2.0;
    const double px = event.last_x - cx;
    const double py = event.last_y - cy;
    const double qx = event.x - cx;
    const double qy = event.y - cy;
    if (std::hypot(px, py) < kMinRadiusPx || std::hypot(qx, qy) < kMinRadiusPx) {
      ++skipped_moves_;
    } else {
      // Screen y points down: cross(p, q) = px * qy - py * qx > 0 means q is clockwise from p.
      const double d = std::atan2(px * qy - py * qx, px * qx + py * qy);
      // Measured 2026-12-17 10:36: with -d the map turned opposite to the finger (finger swept
      // +68 deg clockwise, map turned 67 deg counter-clockwise), so add the clockwise sweep.
      angle_property_->add(static_cast<float>(d));
      orientCamera();
      context_->queueRender();
      emitConfigChanged();
    }
  }

  if (event.wheel_delta != 0) {
    scale_property_->multiply(1.0f - (-event.wheel_delta) * 0.001f);
    context_->queueRender();
    emitConfigChanged();
  }
}

}  // namespace r2_rviz_plugins

PLUGINLIB_EXPORT_CLASS(r2_rviz_plugins::TouchTopDownViewController, rviz_common::ViewController);
