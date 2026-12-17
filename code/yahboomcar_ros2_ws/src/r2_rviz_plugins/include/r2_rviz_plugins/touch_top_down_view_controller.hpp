// 2026-12-17: top-down map view for the R2 touch screen.
// TopDownOrtho (rviz_default_plugins::view_controllers::FixedOrientationOrthoViewController) maps a
// left-button drag to rotation and Shift + left drag to moving the map. A touch screen sends a
// one-finger drag as a left-button drag, so the map turned when the user wanted to move it.
// This controller only changes that mapping; everything else is the standard TopDownOrtho.
#ifndef R2_RVIZ_PLUGINS__TOUCH_TOP_DOWN_VIEW_CONTROLLER_HPP_
#define R2_RVIZ_PLUGINS__TOUCH_TOP_DOWN_VIEW_CONTROLLER_HPP_

#include "rviz_default_plugins/view_controllers/ortho/fixed_orientation_ortho_view_controller.hpp"

namespace r2_rviz_plugins
{

class TouchTopDownViewController
  : public rviz_default_plugins::view_controllers::FixedOrientationOrthoViewController
{
  Q_OBJECT

public:
  TouchTopDownViewController() = default;

  // left drag: move the map; Ctrl + left drag: rotate; wheel or right drag: zoom; middle drag: move
  void handleMouseEvent(rviz_common::ViewportMouseEvent & event) override;
};

}  // namespace r2_rviz_plugins

#endif  // R2_RVIZ_PLUGINS__TOUCH_TOP_DOWN_VIEW_CONTROLLER_HPP_
