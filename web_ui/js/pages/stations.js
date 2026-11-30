// Stations page (spec 8.4 / 13.3 "Stations", ADR 0008): teach a station at the robot's pose, set the cart
// occupancy, delete. The mission_manager owns the database (/map/upsert_station, /map/delete_station,
// /mission/set_cart_location) and publishes /web/stations.
import * as ros from "../ros.js";
import * as state from "../state.js";
import { t } from "../i18n.js";
import { FILL_STATES, errorKey } from "../mission.js";

const SRV = "robotros_interfaces/srv/";

/**
 * Save a station at the robot's current pose (position and heading). Returns the service promise, or null when the
 * pose is unknown. Used by the Stations page and the drive panel on the map (ADR 0010).
 */
export function teachStation(name, kind, occupied) {
  const pose = state.get("pose");
  if (!pose) return null;
  const station = {
    id: 0,
    name: name.trim(),
    kind,
    pose: { x: pose.x, y: pose.y, theta: pose.yaw },
    approach_distance: 0.4,
    enabled: true,
    occupied: kind === "STORAGE" && occupied,
    cart_name: "",
  };
  return ros.callService("/map/upsert_station", SRV + "UpsertStation", { station });
}

export function initStationsPage(root) {
  const name = root.querySelector("#station-name");
  const kind = root.querySelector("#station-kind");
  const occupied = root.querySelector("#station-occupied");
  const result = root.querySelector("#station-result");
  const list = root.querySelector("#station-list");
  const show = (res, okKey, args = {}) => {
    result.textContent = res.success ? t(okKey, args) : t(errorKey(res.error_code));
    result.dataset.ok = String(res.success);
  };
  const lost = () => (result.textContent = t("ui.connection.lost"));

  root.querySelector("#station-teach").addEventListener("click", () => {
    const res = teachStation(name.value, kind.value, occupied.checked);
    if (!res) {
      result.textContent = t("stations.no_pose");
      return;
    }
    res
      .then((r) => {
        show(r, "stations.saved", { name: name.value.trim() });
        if (r.success) name.value = "";
      })
      .catch(lost);
  });

  const setCart = (s, present) =>
    ros.callService("/mission/set_cart_location", SRV + "SetCartLocation", {
      cart_name: present ? "" : s.cart_name, // "" = new cart with a unique name (never another cart's record)
      station_id: present ? s.id : 0,
    }).then((res) => show(res, "stations.saved", { name: s.name })).catch(lost);

  const remove = (s) =>
    ros.callService("/map/delete_station", SRV + "DeleteStation", { station_id: s.id })
      .then((res) => show(res, "stations.deleted", { name: s.name }))
      .catch(lost);

  const render = () => {
    list.replaceChildren();
    for (const s of state.get("stations") || []) {
      const row = document.createElement("div");
      row.className = "row";
      row.dataset.stationId = String(s.id);
      const main = document.createElement("div");
      main.className = "grow";
      main.textContent = `${s.name}  (${t(`stations.kind.${s.kind}`)})`;
      const sub = document.createElement("div");
      sub.className = "sub";
      const cart = s.kind === "STORAGE"
        ? (s.occupied ? `${t("stations.cart", { cart: s.cart_name })}, ${t(`fill.${s.cart_fill || "UNKNOWN"}`)}`
          : t("stations.free"))
        : "";
      sub.textContent = [cart, `x ${s.pose.x.toFixed(2)}, y ${s.pose.y.toFixed(2)}`].filter(Boolean).join(" · ");
      main.appendChild(sub);
      row.appendChild(main);
      if (s.kind === "STORAGE" && s.occupied) {
        // Fill state of the cart (ADR 0011): empty / full / being processed (never picked up).
        const group = document.createElement("div");
        group.className = "fill-group";
        for (const f of FILL_STATES) {
          const fb = document.createElement("button");
          fb.textContent = t(`fill.${f}`);
          fb.dataset.fill = f;
          fb.classList.toggle("active", s.cart_fill === f);
          fb.addEventListener("click", () =>
            ros.callService("/mission/set_cart_fill", SRV + "SetCartFill", { station_id: s.id, fill_state: f })
              .then((res) => show(res, "stations.saved", { name: s.name }))
              .catch(lost));
          group.appendChild(fb);
        }
        row.appendChild(group);
      }
      if (s.kind === "STORAGE") {
        const b = document.createElement("button");
        b.textContent = t(s.occupied ? "stations.mark_free" : "stations.mark_cart");
        b.addEventListener("click", () => setCart(s, !s.occupied));
        row.appendChild(b);
      }
      const del = document.createElement("button");
      del.textContent = t("stations.delete");
      del.addEventListener("click", () => remove(s));
      row.appendChild(del);
      list.appendChild(row);
    }
    if (!list.children.length) {
      const empty = document.createElement("div");
      empty.className = "empty";
      empty.textContent = t("stations.none");
      list.appendChild(empty);
    }
  };
  state.on("stations", render);
  window.addEventListener("robotros:lang", render);
  render();
}
