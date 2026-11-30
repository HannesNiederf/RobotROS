-- ADR 0011 (decisions of 30.11.2026): cart fill state, paused orders, manual order within a priority,
-- reason why a waiting order does not start, and orders whose source is chosen at start (nearest empty cart).
ALTER TABLE carts ADD COLUMN fill_state TEXT DEFAULT 'UNKNOWN';
ALTER TABLE orders ADD COLUMN paused INTEGER DEFAULT 0;
ALTER TABLE orders ADD COLUMN sort_key REAL;
ALTER TABLE orders ADD COLUMN wait_reason TEXT;
ALTER TABLE orders ADD COLUMN source_rule TEXT DEFAULT '';
UPDATE orders SET sort_key = id;
