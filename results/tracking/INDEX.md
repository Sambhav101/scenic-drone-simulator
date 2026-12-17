| batch | runs | failing | wall hits | mean robustness | walk / follow settings | job file |
|---|---:|---:|---:|---:|---|---|
| adversary/lead/r0_curved | 7 | 1 | 0 | -0.40 | style=curved; lead_s=3.0 | adv_lead_r0_curved.json |
| adversary/lead/r0_mixed | 5 | 1 | 1 | 0.72 | style=mixed; lead_s=3.0 | adv_lead_r0_mixed.json |
| adversary/lead/r0_uturn | 6 | 1 | 1 | 0.92 | style=uturn; lead_s=3.0 | adv_lead_r0_uturn.json |
| adversary/lead/r0_zigzag | 6 | 0 | 0 | 1.18 | style=zigzag; lead_s=3.0 | adv_lead_r0_zigzag.json |
| adversary/lead/r1_curved | 5 | 0 | 0 | 1.14 | style=curved; lead_s=3.0 | adv_lead_r1_curved.json |
| adversary/lead/r1_mixed | 3 | 0 | 0 | 0.90 | style=mixed; lead_s=3.0 | adv_lead_r1_mixed.json |
| adversary/lead/r1_uturn | 11 | 1 | 1 | 1.01 | style=uturn; lead_s=3.0 | adv_lead_r1_uturn.json |
| adversary/lead/r1_zigzag | 5 | 2 | 2 | 0.26 | style=zigzag; lead_s=3.0 | adv_lead_r1_zigzag.json |
| adversary/lead/r2_curved | 1 | 1 | 1 | -30.35 | style=curved; lead_s=3.0 | adv_lead_r2_curved.json |
| adversary/lead/r2_mixed | 7 | 0 | 0 | 0.93 | style=mixed; lead_s=3.0 | adv_lead_r2_mixed.json |
| adversary/lead/r2_uturn | 10 | 0 | 0 | 1.15 | style=uturn; lead_s=3.0 | adv_lead_r2_uturn.json |
| adversary/lead/r2_zigzag | 6 | 0 | 0 | 1.18 | style=zigzag; lead_s=3.0 | adv_lead_r2_zigzag.json |
| tracking/L10 | 40 | 9 | 6 | -0.42 | lead_s=1.0 | tracking_L10.json |
| tracking/L15 | 40 | 7 | 3 | -0.20 | lead_s=1.5 | tracking_L15.json |
| tracking/L15_new | 40 | 8 | 2 | 0.36 | lead_s=1.5 | tracking_L15_new.json |
| tracking/L15_s20 | 15 | 8 | 1 | -3.34 | lead_s=1.5; slew_mps=2.0 | tracking_L15_s20.json |
| tracking/L15_s25 | 15 | 7 | 1 | -1.89 | lead_s=1.5; slew_mps=2.5 | tracking_L15_s25.json |
| tracking/L20 | 40 | 6 | 3 | -0.40 | lead_s=2.0 | tracking_L20.json |
| tracking/L20_new | 40 | 6 | 2 | 0.73 | lead_s=2.0 | tracking_L20_new.json |
| tracking/L25 | 40 | 5 | 1 | 0.59 | lead_s=2.5 | tracking_L25.json |
| tracking/L25_new | 40 | 4 | 1 | 0.93 | lead_s=2.5 | tracking_L25_new.json |
| tracking/L30 | 40 | 3 | 0 | 0.43 | lead_s=3.0 | tracking_L30.json |
| tracking/L30_adv | 40 | 1 | 0 | 0.46 | lead_s=3.0; advance_radius_m=2.0; advance_margin_m=1.0 | tracking_L30_adv.json |
| tracking/L30_adv2 | 40 | 3 | 0 | 0.43 | lead_s=3.0; advance_radius_m=2.0 | tracking_L30_adv2.json |
| tracking/L30_adv2_new | 40 | 3 | 0 | 0.99 | lead_s=3.0; advance_radius_m=2.0 | tracking_L30_adv2_new.json |
| tracking/L30_adv_new | 40 | 1 | 0 | 1.05 | lead_s=3.0; advance_radius_m=2.0; advance_margin_m=1.0 | tracking_L30_adv_new.json |
| tracking/L30_new | 40 | 3 | 0 | 0.99 | lead_s=3.0 | tracking_L30_new.json |
| tracking/L40 | 40 | 1 | 0 | 0.44 | lead_s=4.0 | tracking_L40.json |
| tracking/aborted_city_L30_before_sidewalks | 1 | 0 | 0 | 0.49 | default | - |
| tracking/aborted_city_adv_before_sidewalks | 1 | 0 | 0 | 0.08 | default | - |
| tracking/aborted_city_base_before_sidewalks | 1 | 0 | 0 | 0.12 | default | - |
| tracking/aborted_city_test_before_joins | 2 | 1 | 1 | 0.90 | default | - |
| tracking/baseline | 40 | 14 | 6 | -1.08 | default | tracking_baseline.json |
| tracking/baseline_contacts | 30 | 14 | 6 | -1.88 | default | tracking_baseline_contacts.json |
| tracking/baseline_new | 40 | 13 | 6 | -0.21 | default | tracking_baseline_new.json |
| tracking/city_L30 | 40 | 2 | 2 | 1.36 | require_occlusion=True; lead_s=3.0 | tracking_city_L30.json |
| tracking/city_L30_brake_diag | 2 | 2 | 2 | -0.32 | require_occlusion=True; lead_s=3.0; brake_decel_mps2=1.5 | tracking_city_L30_brake_diag.json |
| tracking/city_adv | 40 | 2 | 2 | 1.25 | require_occlusion=True; lead_s=3.0; advance_radius_m=2.0; advance_margin_m=1.0 | tracking_city_adv.json |
| tracking/city_base | 40 | 20 | 10 | -1.53 | require_occlusion=True | tracking_city_base.json |
| tracking/city_test | 2 | 0 | 0 | 1.87 | require_occlusion=True; lead_s=3.0 | tracking_city_test.json |
| tracking/fam_curved_L30 | 30 | 4 | 3 | 0.58 | style=curved; lead_s=3.0 | tracking_fam_curved_L30.json |
| tracking/fam_curved_base | 30 | 18 | 10 | -1.85 | style=curved | tracking_fam_curved_base.json |
| tracking/fam_dense_L30 | 30 | 4 | 2 | 0.33 | lead_s=3.0 | tracking_fam_dense_L30.json |
| tracking/fam_dense_adv | 30 | 3 | 2 | 0.75 | lead_s=3.0; advance_radius_m=2.0; advance_margin_m=1.0 | tracking_fam_dense_adv.json |
| tracking/fam_dense_base | 30 | 19 | 7 | -3.37 | default | tracking_fam_dense_base.json |
| tracking/fam_free_L30 | 30 | 3 | 2 | 1.25 | require_occlusion=False; lead_s=3.0 | tracking_fam_free_L30.json |
| tracking/fam_free_base | 30 | 11 | 6 | -0.88 | require_occlusion=False | tracking_fam_free_base.json |
| tracking/fam_low_L30 | 30 | 2 | 0 | 1.22 | lead_s=3.0 | tracking_fam_low_L30.json |
| tracking/fam_low_base | 30 | 14 | 4 | -1.28 | default | tracking_fam_low_base.json |
| tracking/fam_narrow_L30 | 30 | 16 | 5 | -4.08 | lead_s=3.0 | tracking_fam_narrow_L30.json |
| tracking/fam_narrow_base | 30 | 20 | 4 | -7.32 | default | tracking_fam_narrow_base.json |
| tracking/fam_uturn_L30 | 30 | 2 | 1 | 0.95 | style=uturn; lead_s=3.0 | tracking_fam_uturn_L30.json |
| tracking/fam_uturn_base | 30 | 16 | 9 | -2.13 | style=uturn | tracking_fam_uturn_base.json |
| tracking/fam_zigzag_L30 | 30 | 5 | 5 | 0.98 | style=zigzag; lead_s=3.0 | tracking_fam_zigzag_L30.json |
| tracking/fam_zigzag_adv | 30 | 4 | 3 | 0.45 | style=zigzag; lead_s=3.0; advance_radius_m=2.0; advance_margin_m=1.0 | tracking_fam_zigzag_adv.json |
| tracking/fam_zigzag_base | 30 | 18 | 9 | -1.51 | style=zigzag | tracking_fam_zigzag_base.json |
| tracking/g1_n1p5_r4 | 15 | 14 | 4 | -5.58 | slew_near_mps=1.5; slew_ramp_m=4.0 | tracking_g1_n1p5_r4.json |
| tracking/r29 | 15 | 14 | 0 | -11.33 | setpoint_radius_m=2.9 | tracking_r29.json |
| tracking/r37 | 15 | 12 | 0 | -7.52 | setpoint_radius_m=3.7 | tracking_r37.json |
| tracking/r44 | 15 | 10 | 1 | -4.85 | setpoint_radius_m=4.4 | tracking_r44.json |
| tracking/s15 | 40 | 21 | 0 | -2.69 | slew_mps=1.5 | tracking_s15.json |
| tracking/s20 | 40 | 14 | 0 | -1.06 | slew_mps=2.0 | tracking_s20.json |
| tracking/s20_new | 40 | 13 | 1 | -0.39 | slew_mps=2.0 | tracking_s20_new.json |
| tracking/s25 | 40 | 14 | 3 | -1.20 | slew_mps=2.5 | tracking_s25.json |
| tracking/s30 | 40 | 16 | 5 | -0.87 | slew_mps=3.0 | tracking_s30.json |
| tracking/v1_slew_brake | 7 | 3 | 0 | -3.02 | slew_mps=2.0; brake_decel_mps2=1.5 | tracking_v1_slew_brake.json |
| tracking/v1b_filter | 15 | 11 | 5 | -5.20 | filter_tau_s=1.0; brake_decel_mps2=1.5 | tracking_v1b_filter.json |
| tracking/v1c_brake_only | 15 | 7 | 6 | -3.39 | brake_decel_mps2=1.5 | tracking_v1c_brake_only.json |
| tracking/v1d_slew3 | 15 | 10 | 3 | -2.87 | slew_mps=3.0; brake_decel_mps2=1.5 | tracking_v1d_slew3.json |
| tracking/v2_predict | 15 | 11 | 0 | -4.06 | slew_mps=2.0; brake_decel_mps2=1.5; predict_horizon_s=4.0 | tracking_v2_predict.json |
| tracking/v3a_w4_s2 | 15 | 8 | 6 | -3.40 | slew_mps=2.0; slew_window_s=4.0 | tracking_v3a_w4_s2.json |
| tracking/v3b_w4_s1p5 | 15 | 8 | 6 | -3.30 | slew_mps=1.5; slew_window_s=4.0 | tracking_v3b_w4_s1p5.json |
| tracking/v3c_w8_s2 | 15 | 11 | 6 | -4.01 | slew_mps=2.0; slew_window_s=8.0 | tracking_v3c_w8_s2.json |
| tracking/videos | 3 | 2 | 1 | -10.24 | default | tracking_videos.json |
| tracking/videos_try1_low_camera | 3 | 2 | 1 | -10.24 | default | - |
| tracking/videos_try2_high_tilted | 3 | 2 | 1 | -10.24 | default | - |
| tracking/videos_try3_low_topdown | 3 | 2 | 1 | -10.24 | default | - |
| tracking/videos_try4_high_topdown | 3 | 2 | 1 | -10.24 | default | - |
