# Metrics families

In the table below, `...` stands for the part of the prefix already
written.

| Group | Families |
|---|---|
| identity | `ntpbox_info` (version, slot and reset reason as labels), `ntpbox_uptime_seconds`, `ntpbox_boots_total`, `ntpbox_ota_confirmed` |
| memory | `ntpbox_heap_free_bytes`, `ntpbox_heap_min_free_bytes`, `ntpbox_heap_largest_block_bytes` (internal SRAM), `ntpbox_psram_free_bytes`, `ntpbox_psram_total_bytes` |
| API | `ntpbox_api_token_set`, `ntpbox_api_requests_total`, `ntpbox_api_refused_total`, `ntpbox_log_dropped_bytes_total` |
| clock source | `ntpbox_time_owner_info{owner=...}`, `ntpbox_time_fallback_total`, `ntpbox_time_fallback_age_seconds` |
| the receiver | `ntpbox_gps_locked`, `..._fix`, `..._satellites`, `..._satellites_used`, `..._time_valid`, `..._fix_ok`, `..._anchored`, `..._pps_total`, `..._pps_age_seconds` |
| the UART | `ntpbox_gps_uart_rx_bytes_total`, `..._tx_bytes_total`, `..._parity_total`, `..._framing_total`, `..._overrun_total`, `ntpbox_gps_frames_total`, `..._frames_dropped_checksum_total`, `..._frames_dropped_length_total`, `..._baud_rescans_total` |
| the watchdogs | `ntpbox_gps_stream_age_seconds`, `..._stream_stalled`, `..._stream_recoveries_total`, `ntpbox_gps_task_silent_seconds` |
| signal and geometry | `ntpbox_gps_cn0_max_db_hz`, `..._cn0_mean_db_hz`, `ntpbox_gps_dop{dimension=...}` (geometric, position, horizontal, vertical), `..._jamming_index`, `..._agc_count`, `..._noise_per_ms` |
| the receiver's own accuracy | `ntpbox_gps_time_accuracy_seconds`, `..._frequency_accuracy_ppb`, `..._quantisation_error_seconds` |
| the servo | `ntpbox_clock_phase_error_seconds`, `..._phase_filtered_seconds`, `..._phase_steps_total`, `..._phase_step_ppb`, `ntpbox_clock_rate_ppb`, `ntpbox_clock_rate_samples`, `ntpbox_gps_dispersion_seconds`, `..._servo_steps_total`, `..._servo_clamps_total`, `..._edge_outliers_total`, `..._edge_rejects_total`, `..._stamp_jitter_seconds` |
| antenna and holdover | `ntpbox_gps_antenna_short`, `..._antenna_latched`, `..._pps_suppressed_seconds`, `..._last_holdover_seconds`, `..._last_holdover_error_seconds` |
| u-center | `ntpbox_gps_bridge_active`, `..._bridge_clients`, `..._bridge_sessions_total`, `..._bridge_refused_total`, `..._bridge_rx_bytes_total`, `..._bridge_tx_bytes_total` |
| the site's position | `ntpbox_gps_time_mode_info{mode=...}`, `..._hold_validated`, `..._survey_elapsed_seconds`, `..._survey_target_seconds`, `..._survey_accuracy_metres` |
| the upstream | `ntpbox_upstream_locked`, `..._reachable`, `..._last_sync_seconds` |
| hardware stamps | `ntpbox_phc_hardware`, `ntpbox_hw_rx_stamps_total`, `ntpbox_hw_tx_stamps_total`, `ntpbox_hw_tx_missing_total`, `ntpbox_hw_tx_errors_total` |
| PTP | `ntpbox_ptp_info{mode=...}`, `ntpbox_ptp_frames_total`, `..._sync_sent_total`, `..._announce_sent_total`, `..._delay_resp_total`, `ntpbox_ptp_slave_offset_seconds`, `..._slave_measured_total` |
| serving | `ntpbox_ntp_serving`, `..._stratum`, `..._leap`, `..._demoted`, `..._root_delay_seconds`, `..._root_dispersion_seconds`, `..._requests_total`, `..._answered_total`, `..._kod_total`, `..._dropped_total`, `..._clients`, `..._rate_per_minute`, `..._tx_lag_seconds`, `..._tx_scatter_seconds`, `..._tx_corrected_total`, `..._serve_bound_seconds`, `..._malformed_total`, `..._limited_total`, `..._interleaved_*`, `..._fast_dropped_total`, `..._fast_depth`, `..._fast_pushed_total`, `..._fast_popped_total`, `..._fast_max_depth` |
| responder profile | `ntpbox_ntp_serve_prof_requests_total`, `..._total_avg_us`, `..._ref_avg_us`, `..._build_avg_us`, `..._send_avg_us`, `..._total_max_us`, `..._send_max_us` |
| clients | `ntpbox_ntp_clients_tracked`, `ntpbox_ntp_clients_distinct`, `ntpbox_ntp_client_evictions_total`, `ntpbox_ntp_client_events_dropped_total`, `ntpbox_ntp_client_events_coalesced_total` |

The families that only apply sometimes are absent rather than zero. So are the
receiver's. Each waits for the message that answers it:

- the UART counters, until MON-IO has answered
- the C/N0 group, until satellites are being used
- the DOP group, until NAV-DOP has arrived
- the accuracy pair, until NAV-CLOCK has
- the jamming group, until MON-HW has answered (which does not need a fix)
- the bridge counters, until a u-center session has opened
- the survey group, until a survey is running

An absent family means not applicable now. `ntpbox_gps_locked`,
`ntpbox_ntp_serving` and `ntpbox_link_up` are the flags that say whether the
rest of the group means anything. `ntpbox_info`, `ntpbox_time_owner_info`,
`ntpbox_ptp_info` and `ntpbox_gps_time_mode_info` report the version, slot,
reset reason, clock owner, PTP mode and time mode as labels.
