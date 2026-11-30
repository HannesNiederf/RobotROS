# Spec: softwarespezifikation.md section 5.1 and 9.3.
string TYPE_TRANSPORT="TRANSPORT"
string TYPE_GOTO_POINT="GOTO_POINT"
string TYPE_GOTO_DOCK="GOTO_DOCK"
string TYPE_FETCH_EMPTY="FETCH_EMPTY"  # chosen here (ADR 0011): TRANSPORT whose source is picked at start

string STATE_QUEUED="QUEUED"
string STATE_ACTIVE="ACTIVE"
string STATE_DEFERRED="DEFERRED"
string STATE_COMPLETED="COMPLETED"
string STATE_CANCELLED="CANCELLED"

string STEP_PICKUP_NAV="PICKUP_NAV"
string STEP_ENGAGE="ENGAGE"
string STEP_DEST_NAV="DEST_NAV"
string STEP_RELEASE="RELEASE"
string STEP_DONE="DONE"
string STEP_NAV="NAV"

string ORIGIN_USER="USER"
string ORIGIN_SYSTEM="SYSTEM"

uint32 id
string type
uint8 priority            # ADR 0011: 3 = normal, 6 = urgent, 9 = next (was 0-9, D-14)
uint32 source_station_id
uint32 dest_station_id
geometry_msgs/Pose2D goal
string state
string step
string error_code
string error_detail
uint8 attempts
string created_at
string origin
# Chosen here (ADR 0011, decisions of 30.11.2026):
bool paused               # waiting order held back by the operator; others run first
string wait_reason        # why a QUEUED order does not start now, e.g. DEST_OCCUPIED, NO_EMPTY_CART ("" = none)
string source_rule        # "" = fixed source; NEAREST_EMPTY = nearest empty cart, chosen at start
