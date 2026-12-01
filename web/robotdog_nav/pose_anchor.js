/* Pure map-to-odometry anchoring helpers. Angles are degrees, clockwise from map north. */
(function (root) {
  "use strict";
  const wrap = angle => ((angle + 180) % 360 + 360) % 360 - 180;
  function snapshot(start, heading) {
    const x = Number(start.x), y = Number(start.y), h = Number(heading);
    if (![x, y, h].every(Number.isFinite)) throw new TypeError("起点坐标和朝向必须是有限数字。");
    return Object.freeze({ x, y, h: wrap(h) });
  }
  function transform(selected, raw) {
    const h = wrap(selected.h - Number(raw.yaw_deg));
    const radians = h * Math.PI / 180;
    const ox = Number(raw.x_m), oy = Number(raw.y_m);
    return Object.freeze({ x: selected.x - (ox * Math.sin(radians) + oy * Math.cos(radians)),
      y: selected.y - (ox * Math.cos(radians) - oy * Math.sin(radians)), h });
  }
  function mapPose(anchor, raw) {
    const radians = anchor.h * Math.PI / 180;
    const ox = Number(raw.x_m), oy = Number(raw.y_m);
    return { x: anchor.x + ox * Math.sin(radians) + oy * Math.cos(radians),
      y: anchor.y + ox * Math.cos(radians) - oy * Math.sin(radians),
      h: wrap(anchor.h + Number(raw.yaw_deg)) };
  }
  root.RobotdogPoseAnchor = { wrap, snapshot, transform, mapPose };
  if (typeof module !== "undefined") module.exports = root.RobotdogPoseAnchor;
})(typeof globalThis !== "undefined" ? globalThis : this);
