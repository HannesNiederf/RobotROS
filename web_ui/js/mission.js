// Pure helpers for the mission parts of the UI (ADR 0008): acknowledge dialog, orders and stations.
// No DOM, no ROS: tested with node --test (web_ui/test/mission.test.mjs).

export const SAFETY_ARMED = 3;
const SAFETY_ESTOP = 1;
const OPEN = ["ACTIVE", "QUEUED", "DEFERRED"];

/**
 * Buttons of the acknowledge dialog (spec 6.3). The dialog shows while the robot is not armed (BOOT_LOCKED,
 * WAIT_ACK, ESTOP). Arming is only possible with the E-stop button released. With a stored active order the
 * operator chooses resume / keep paused / cancel, otherwise there is one "arm" button.
 * @returns {{show: boolean, enabled: boolean, buttons: {key: string, mode: string}[], messageKey: string}}
 */
export function ackDialog(conn, safety, status) {
  const live = conn === "connected";
  if (!live || !safety || safety.state === SAFETY_ARMED) {
    return { show: false, enabled: false, buttons: [], messageKey: "" };
  }
  const pressed = safety.state === SAFETY_ESTOP || safety.estop_pressed;
  const hasOrder = !!(status && status.active_order_id);
  const buttons = hasOrder
    ? [
        { key: "ack.arm_resume", mode: "RESUME" },
        { key: "ack.arm_keep", mode: "KEEP_PAUSED" },
        { key: "ack.arm_cancel", mode: "CANCEL_ORDER" },
      ]
    : [{ key: "ack.arm", mode: "RESUME" }];
  return {
    show: true,
    enabled: !pressed,
    buttons,
    messageKey: pressed ? "ack.release_estop" : hasOrder ? "ack.with_order" : "ack.text",
  };
}

/** Open orders first (as sent by the mission: queue order), then finished ones, at most `limit` finished. */
export function orderRows(orders = [], limit = 10) {
  const open = orders.filter((o) => OPEN.includes(o.state));
  const done = orders.filter((o) => !OPEN.includes(o.state)).slice(0, limit);
  return [...open, ...done];
}

/** Priority levels (ADR 0011): value sent with the order, i18n key. */
export const PRIORITIES = [
  { value: 3, key: "priority.NORMAL" },
  { value: 6, key: "priority.URGENT" },
  { value: 9, key: "priority.NOW" },
];

/** Level key of a stored priority number (old orders 0-9 map onto the three levels). */
export function priorityKey(p) {
  return p >= 9 ? "priority.NOW" : p >= 6 ? "priority.URGENT" : "priority.NORMAL";
}

/** Actions the operator may take on an order (the mission checks again). */
export function orderActions(order, status) {
  const out = [];
  const waiting = order.state === "QUEUED" || order.state === "DEFERRED";
  if (waiting) out.push("MOVE_UP", "MOVE_DOWN", order.paused ? "UNPAUSE" : "PAUSE");
  if (OPEN.includes(order.state)) out.push("CANCEL");
  if (order.state === "DEFERRED") out.push("RETRY");
  const paused = status && status.active_order_id === order.id && status.state === "AWAIT_RESUME";
  if (paused) out.push("RESUME_AT_STEP");
  return out;
}

/** "Station name" for an id, "#id" if unknown, "" for 0. */
export function stationName(stations, id) {
  if (!id) return "";
  const s = (stations || []).find((st) => st.id === id);
  return s ? s.name : `#${id}`;
}

/** i18n key and arguments describing an order. */
export function orderText(order, stations) {
  if (order.type === "TRANSPORT" && order.source_rule === "NEAREST_EMPTY") {
    const from = stationName(stations, order.source_station_id);
    return {
      key: from ? "orders.fetch_empty_from" : "orders.fetch_empty",
      args: { from, to: stationName(stations, order.dest_station_id) },
    };
  }
  if (order.type === "TRANSPORT") {
    return {
      key: "orders.transport",
      args: { from: stationName(stations, order.source_station_id), to: stationName(stations, order.dest_station_id) },
    };
  }
  if (order.type === "GOTO_POINT") {
    return { key: "orders.goto_point", args: { x: order.goal.x.toFixed(2), y: order.goal.y.toFixed(2) } };
  }
  return { key: "orders.goto_dock", args: {} };
}

/**
 * Station choices for a new transport: all enabled storage places. Whether a cart is there or the destination is
 * free is checked right before the start (ADR 0011), so places that are not ready yet can be chosen.
 */
export function transportChoices(stations = []) {
  const storage = stations.filter((s) => s.kind === "STORAGE" && s.enabled);
  return { sources: storage, dests: storage };
}

/** Text key of a waiting order's reason ("" = none). */
export function waitKey(order) {
  if (order.paused) return "orders.paused";
  return order.state === "QUEUED" && order.wait_reason ? `orders.wait.${order.wait_reason}` : "";
}

/** Fill states the operator can set for a cart (ADR 0011). */
export const FILL_STATES = ["EMPTY", "FULL", "PROCESSING"];

/** Error text key for a mission error code ("" -> ""). */
export function errorKey(code) {
  return code ? `error.${code}` : "";
}
