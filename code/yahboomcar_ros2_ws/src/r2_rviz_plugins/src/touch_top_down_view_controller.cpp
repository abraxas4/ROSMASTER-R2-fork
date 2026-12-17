#include <pluginlib/class_list_macros.hpp>
#include "r2_rviz_plugins/touch_top_down_view_controller.hpp"

#include <cmath>
#include <string>

#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QWidget>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>

namespace r2_rviz_plugins
{

namespace
{
// Below this distance (px) from the view centre the swept angle is too noisy to use.
constexpr double kMinRadiusPx = 20.0;
}  // namespace


namespace
{
const char * kInteractClass = "rviz_default_plugins/Interact";

std::string classOf(rviz_common::Tool * tool)
{
  return tool != nullptr ? tool->getClassId().toStdString() : "none";
}

std::string toolClasses(rviz_common::ToolManager * tm)
{
  std::string ids;
  for (int i = 0; i < tm->numTools(); ++i) {
    ids += (i ? ", " : "") + tm->getTool(i)->getClassId().toStdString();
  }
  return ids;
}
}  // namespace

void TouchTopDownViewController::onInitialize()
{
  FixedOrientationOrthoViewController::onInitialize();
  auto logger = rclcpp::get_logger("r2_rviz_plugins");

  // 2026-12-17 11:20 user request: 2D Pose Estimate and 2D Goal Pose are the first tools in the
  // toolbar (scripts/rviz/nav_saved_map.rviz). RViz makes the first loaded tool the default and
  // current tool, which would then be 2D Pose Estimate, so a touch on the map could publish
  // /initialpose. Keep Interact as the default and current tool instead.
  rviz_common::ToolManager * tm = context_->getToolManager();
  if (tm != nullptr) {
    rviz_common::Tool * interact = nullptr;
    for (int i = 0; i < tm->numTools(); ++i) {
      if (tm->getTool(i)->getClassId() == kInteractClass) {
        interact = tm->getTool(i);
      }
    }
    if (interact != nullptr) {
      rviz_common::Tool * before_default = tm->getDefaultTool();
      rviz_common::Tool * before_current = tm->getCurrentTool();
      tm->setDefaultTool(interact);
      tm->setCurrentTool(interact);
      RCLCPP_INFO(
        logger,
        "TouchTopDown: default tool %s -> %s, current tool %s -> %s (tool order: %s)",
        classOf(before_default).c_str(), classOf(tm->getDefaultTool()).c_str(),
        classOf(before_current).c_str(), classOf(tm->getCurrentTool()).c_str(),
        toolClasses(tm).c_str());
    } else {
      RCLCPP_WARN(
        logger,
        "TouchTopDown: Interact tool not found, default tool left as %s (tool order: %s)",
        classOf(tm->getDefaultTool()).c_str(), toolClasses(tm).c_str());
    }
  }

  // 2026-12-17 11:20 user request: in the 429 px wide RViz the toolbar shows text beside the icons,
  // so only the first tools fit and the rest go into the ">>" overflow menu, which opens behind the
  // map. Show icons only, so every tool (Pose, Goal first) is visible without ">>".
  QTimer::singleShot(0, qApp, [logger]() {
      QToolBar * tools = nullptr;
      // top-level windows are not children of qApp, so search all widgets
      for (auto * w : QApplication::allWidgets()) {
        auto * tb = qobject_cast<QToolBar *>(w);
        if (tb != nullptr && tb->objectName() == "Tools") {
          tools = tb;
        }
      }
      if (tools == nullptr) {
        RCLCPP_WARN(logger, "TouchTopDown: toolbar 'Tools' not found, toolbar style unchanged");
        return;
      }
      tools->setToolButtonStyle(Qt::ToolButtonIconOnly);
      for (auto * a : tools->actions()) {
        auto * btn = qobject_cast<QToolButton *>(tools->widgetForAction(a));
        if (btn != nullptr && !a->text().isEmpty()) {
          btn->setToolTip(a->text());
        }
      }
      // check after the layout has been redone
      QTimer::singleShot(500, tools, [logger, tools]() {
          QToolButton * ext = tools->findChild<QToolButton *>("qt_toolbar_ext_button");
          const bool overflow = ext != nullptr && ext->isVisible();
          QStringList shown;
          for (auto * a : tools->actions()) {
            auto * btn = qobject_cast<QToolButton *>(tools->widgetForAction(a));
            if (btn != nullptr && btn->isVisible() && !a->text().isEmpty()) {
              shown << a->text();
            }
          }
          RCLCPP_INFO(
            logger,
            "TouchTopDown: toolbar icons only, toolbar %dx%d, overflow '>>' button %s, visible "
            "tool buttons: %s",
            tools->width(), tools->height(), overflow ? "visible" : "hidden",
            shown.join(", ").toStdString().c_str());
        });
    });
}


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
