// 2026-12-17: top-down map view for the R2 touch screen.
// 10:30 user request: a one-finger drag (= left-button drag) turns the map; the map is moved with
// the arrow buttons of the R2 operator app. (09:58-10:30 the mapping was the opposite: left drag
// moved the map, Ctrl + left drag turned it.)
// The turn follows the finger: the map turns by the angle the finger sweeps around the centre of
// the view (TopDownOrtho itself turns by the horizontal mouse movement only).
// Middle drag / Shift + left drag move the map, wheel / right drag zoom: standard TopDownOrtho.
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

  // left drag: turn the map (follows the finger); wheel or right drag: zoom; middle drag: move
  void handleMouseEvent(rviz_common::ViewportMouseEvent & event) override;

protected:
  // 2026-12-17 11:20: keep Interact as default/current tool and show toolbar icons only.
  void onInitialize() override;

private:
  bool turning_ = false;
  int skipped_moves_ = 0;
};

}  // namespace r2_rviz_plugins

#endif  // R2_RVIZ_PLUGINS__TOUCH_TOP_DOWN_VIEW_CONTROLLER_HPP_
