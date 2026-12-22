# wibotic_connector_can

Reads a WiBotic Onboard Charger (OC) receiver over SocketCAN and publishes its measurements to ROS 2.

## Protocol notes

The OC speaks DroneCAN (UAVCAN v0) after power-up. Once it sees certain traffic it switches its
telemetry to Cyphal (UAVCAN v1) and stays there until it loses power. On a WCH01 receiver a single
v0 `param.GetSet` request is enough: this node's charger enable service, or any other tool that
writes a parameter, flips it. The node therefore decodes `WiBoticInfo` in both protocols:

- DroneCAN: message type 20200, nine float16 fields.
- Cyphal: subject 4050, `dsdl_wibotic.WiBoticInfo.1.0`. WiBotic does not publish this type. Its
  layout was mapped from captures on and off the dock: seven float32 fields (`v_mon_batt`,
  `i_battery`, `v_rect`, `v_mon_charger`, `target_i_batt`, `i_charger`, `t_board`) and one
  undocumented byte. `i_single_charger2` and `i_single_charger3` are NaN.

Parameter writes always use DroneCAN `param.GetSet`, which the OC answers in either mode.

## ROS Nodes

### wibotic_connector_can

#### Publishes

- `wibotic_info` [*wibotic_msgs/WiboticInfo*]: Charger measurements, one message per received
  `WiBoticInfo` (about 1 Hz). Fields the current protocol does not carry are NaN.
- `/diagnostics` [*diagnostic_msgs/DiagnosticArray*]: Protocol in use, age of the last message,
  CRC and frame sequence errors, failed charger enable writes.

#### Services

- `wibotic_charger_enable` [*std_srvs/SetBool*]: Writes the charger's ChargerEnable parameter and
  confirms the value from its reply.

#### Parameters

- `can_iface_name` [*string*, default: **can0**]: SocketCAN interface of the receiver.
- `charger_enable_on_start` [*string*, default: **keep**]: `keep` sends nothing at startup,
  `enable` or `disable` writes ChargerEnable once.
- `data_timeout` [*double*, default: **3.0**]: Seconds without `WiBoticInfo` before diagnostics
  warn.
- `max_service_call_retries` [*int*, default: **3**]: Attempts of one ChargerEnable write.
- `receiver_node_id` [*int*, default: **18**]: Node ID of the OC.
- `service_call_timeout` [*double*, default: **0.5**]: Seconds to wait for the OC's reply to one
  attempt.
- `uavcan_node_id` [*int*, default: **20**]: DroneCAN node ID used for parameter requests.

The process exits with code 1 if the CAN interface cannot be opened or fails at runtime.
