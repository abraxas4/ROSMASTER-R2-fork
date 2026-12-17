#include "r2_rviz_plugins/touch_top_down_view_controller.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/viewport_mouse_event.hpp>

namespace r2_rviz_plugins
{

void TouchTopDownViewController::handleMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // The base class moves the map on Shift + left drag. Hold Shift for it unless Ctrl is down;
  // Ctrl + left drag is passed on without Shift, which the base class turns into rotation.
  if (event.modifiers & Qt::ControlModifier) {
    event.modifiers &= ~Qt::KeyboardModifiers(Qt::ControlModifier);
  } else {
    event.modifiers |= Qt::ShiftModifier;
  }
  FixedOrientationOrthoViewController::handleMouseEvent(event);
}

}  // namespace r2_rviz_plugins

PLUGINLIB_EXPORT_CLASS(r2_rviz_plugins::TouchTopDownViewController, rviz_common::ViewController)
