# T2b 常驻模式采样分析（60 帧，1 Hz，含 detail）

- 来源：`25_t2b_persistent_sampling.txt`（容器以 `AIRACE_NAV2_SKIP_PROBE=1` 常驻）

## 逐帧表

| i | t_s | loc_valid | exact_tf | reason | detail | age_s | mc_age_s | graph_active | nav2_connected | nav2_err | nav2_msg | nav2_rej | nav2_age |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 | F | F | no_fresh_timestamp_matched_tf | Lookup would require extrapolation into the future.  Requested time 1517157745.569755077 but the latest data is at time 1517157744.974634886, when looking up transform from frame [base_link] to frame [map] | - | 2599.7378333995134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 2 | 1 | F | F | no_fresh_timestamp_matched_tf | Lookup would require extrapolation into the future.  Requested time 1517157746.872728109 but the latest data is at time 1517157746.268846989, when looking up transform from frame [base_link] to frame [map] | - | 2601.0928759335134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 3 | 3 | F | F | no_fresh_timestamp_matched_tf | Lookup would require extrapolation into the future.  Requested time 1517157748.272752047 but the latest data is at time 1517157747.672204971, when looking up transform from frame [base_link] to frame [map] | - | 2602.5192418725132 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 4 | 4 | F | F | no_fresh_timestamp_matched_tf | Lookup would require extrapolation into the future.  Requested time 1517157749.572478056 but the latest data is at time 1517157748.969352007, when looking up transform from frame [base_link] to frame [map] | - | 2603.8367121665133 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 5 | 6 | F | T | matched_pose_expired | - | 0.6013384074703936 | 2605.1471147945135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 6 | 7 | F | F | no_fresh_timestamp_matched_tf | Lookup would require extrapolation into the future.  Requested time 1517157752.468769073 but the latest data is at time 1517157751.869518042, when looking up transform from frame [base_link] to frame [map] | - | 2606.6147156085135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 7 | 8 | T | T | matched_at_cloud_stamp | - | 0.45796915173104935 | 2608.099910836514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 8 | 10 | T | T | matched_at_cloud_stamp | - | 0.33808595988148227 | 2609.4814058585134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 9 | 11 | T | T | matched_at_cloud_stamp | - | 0.3707842360695395 | 2610.9132686485136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 10 | 13 | T | T | matched_at_cloud_stamp | - | 0.28994009027337597 | 2612.432505994514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 11 | 14 | T | T | matched_at_cloud_stamp | - | 0.4145826731955822 | 2613.858271569514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 12 | 16 | T | T | matched_at_cloud_stamp | - | 0.35947151023219703 | 2615.216629178514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 13 | 17 | T | T | matched_at_cloud_stamp | - | 0.3281880441231806 | 2616.6706954715137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 14 | 18 | T | T | matched_at_cloud_stamp | - | 0.30084317542514327 | 2618.0486283375135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 15 | 20 | T | T | matched_at_cloud_stamp | - | 0.4860659808209675 | 2619.7348262175133 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 16 | 21 | T | T | matched_at_cloud_stamp | - | 0.36553062702614625 | 2621.1119041865136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 17 | 23 | T | T | matched_at_cloud_stamp | - | 0.2923349021266404 | 2622.5364678155133 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 18 | 24 | T | T | matched_at_cloud_stamp | - | 0.3636343230041348 | 2623.9060014685138 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 19 | 26 | T | T | matched_at_cloud_stamp | - | 0.3963452576931559 | 2625.343833214514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 20 | 27 | T | T | matched_at_cloud_stamp | - | 0.4842154640505214 | 2626.8295678135137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 21 | 29 | T | T | matched_at_cloud_stamp | - | 0.38150971635377573 | 2628.222928489514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 22 | 30 | T | T | matched_at_cloud_stamp | - | 0.32496505562176026 | 2629.6690846965134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 23 | 31 | T | T | matched_at_cloud_stamp | - | 0.28778441067424865 | 2631.028870529514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 24 | 33 | T | T | matched_at_cloud_stamp | - | 0.30467865754962986 | 2632.5523106185137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 25 | 34 | T | T | matched_at_cloud_stamp | - | 0.42778630324937694 | 2634.047126688514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 26 | 36 | T | T | matched_at_cloud_stamp | - | 0.3505479692271365 | 2635.3935977145134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 27 | 37 | T | T | matched_at_cloud_stamp | - | 0.31256186509699546 | 2636.7578438005135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 28 | 39 | T | T | matched_at_cloud_stamp | - | 0.28746764551306114 | 2638.2301275595137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 29 | 40 | T | T | matched_at_cloud_stamp | - | 0.4447216369621856 | 2639.5867000135136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 30 | 41 | T | T | matched_at_cloud_stamp | - | 0.3778570411268447 | 2640.9204032865136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 31 | 43 | T | T | matched_at_cloud_stamp | - | 0.31757454474427504 | 2642.3616780155135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 32 | 44 | T | T | matched_at_cloud_stamp | - | 0.294974348042615 | 2643.737521750514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 33 | 46 | T | T | matched_at_cloud_stamp | - | 0.3807975028767032 | 2645.224000238514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 34 | 47 | T | T | matched_at_cloud_stamp | - | 0.32927493885517833 | 2646.690388003514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 35 | 48 | T | T | matched_at_cloud_stamp | - | 0.37321026005247404 | 2648.2162339345136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 36 | 50 | T | T | matched_at_cloud_stamp | - | 0.4741359413228565 | 2649.716755211514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 37 | 52 | T | T | matched_at_cloud_stamp | - | 0.47104503911123174 | 2651.2200863055136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 38 | 53 | T | T | matched_at_cloud_stamp | - | 0.4291784600227402 | 2652.676594504514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 39 | 54 | T | T | matched_at_cloud_stamp | - | 0.4322685021197685 | 2654.0871715075136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 40 | 56 | T | T | matched_at_cloud_stamp | - | 0.4947470350043659 | 2655.538369291514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 41 | 57 | T | T | matched_at_cloud_stamp | - | 0.2974378360368064 | 2656.9397693665137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 42 | 59 | T | T | matched_at_cloud_stamp | - | 0.2857931751573233 | 2658.428866853514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 43 | 60 | T | T | matched_at_cloud_stamp | - | 0.488828613169062 | 2659.931298120514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 44 | 62 | T | T | matched_at_cloud_stamp | - | 0.3568430288878517 | 2661.5045111205136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 45 | 63 | T | T | matched_at_cloud_stamp | - | 0.4100211716540798 | 2662.9538860825137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 46 | 65 | T | T | matched_at_cloud_stamp | - | 0.24442488644854166 | 2664.292382255514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 47 | 66 | T | T | matched_at_cloud_stamp | - | 0.28653177335445434 | 2665.632065971514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 48 | 67 | T | T | matched_at_cloud_stamp | - | 0.347911382539678 | 2667.0897650755132 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 49 | 69 | T | T | matched_at_cloud_stamp | - | 0.3004554314034067 | 2668.5443227395135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 50 | 70 | T | T | matched_at_cloud_stamp | - | 0.4006631381594161 | 2669.9438936875135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 51 | 72 | T | T | matched_at_cloud_stamp | - | 0.3062007746443669 | 2671.4524767645134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 52 | 73 | T | T | matched_at_cloud_stamp | - | 0.581749566911185 | 2672.827553058514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 53 | 75 | F | T | matched_pose_expired | - | 0.6775105814508606 | 2674.2221277115136 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 54 | 76 | T | T | matched_at_cloud_stamp | - | 0.5080048307536345 | 2675.8555082355138 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 55 | 78 | T | T | matched_at_cloud_stamp | - | 0.30285330215065187 | 2677.4504625505137 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 56 | 79 | T | T | matched_at_cloud_stamp | - | 0.4028819333066167 | 2678.9471184665135 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 57 | 81 | T | T | matched_at_cloud_stamp | - | 0.3887520252160357 | 2680.339590612514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 58 | 82 | T | T | matched_at_cloud_stamp | - | 0.3125802983495305 | 2681.6552357485134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 59 | 83 | T | T | matched_at_cloud_stamp | - | 0.31969349101154876 | 2683.0684593975134 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |
| 60 | 85 | T | T | matched_at_cloud_stamp | - | 0.3950345720522819 | 2684.439042511514 | T | T | connect:[Errno 111] Connection refused | 15 | 0 | - |

## 翻转与取值分布

- **loc_valid**: 变化 3 次；序列 F -> T -> F -> T
- **exact_tf**: 变化 3 次；序列 F -> T -> F -> T
- **reason**: 变化 5 次；序列 no_fresh_timestamp_matched_tf -> matched_pose_expired -> no_fresh_timestamp_matched_tf -> matched_at_cloud_stamp -> matched_pose_expired -> matched_at_cloud_stamp
- **detail**: 变化 6 次；序列 Lookup would require extrapolation into the future.  Requested time 1517157745.569755077 but the latest data is at time 1517157744.974634886, when looking up transform from frame [base_link] to frame [map] -> Lookup would require extrapolation into the future.  Requested time 1517157746.872728109 but the latest data is at time 1517157746.268846989, when looking up transform from frame [base_link] to frame [map] -> Lookup would require extrapolation into the future.  Requested time 1517157748.272752047 but the latest data is at time 1517157747.672204971, when looking up transform from frame [base_link] to frame [map] -> Lookup would require extrapolation into the future.  Requested time 1517157749.572478056 but the latest data is at time 1517157748.969352007, when looking up transform from frame [base_link] to frame [map] -> - -> Lookup would require extrapolation into the future.  Requested time 1517157752.468769073 but the latest data is at time 1517157751.869518042, when looking up transform from frame [base_link] to frame [map] -> -
- **age_s**: 变化 56 次；序列 - -> 0.6013384074703936 -> - -> 0.45796915173104935 -> 0.33808595988148227 -> 0.3707842360695395 -> 0.28994009027337597 -> 0.4145826731955822 -> 0.35947151023219703 -> 0.3281880441231806 -> 0.30084317542514327 -> 0.4860659808209675
- **mc_age_s**: 变化 59 次；序列 2599.7378333995134 -> 2601.0928759335134 -> 2602.5192418725132 -> 2603.8367121665133 -> 2605.1471147945135 -> 2606.6147156085135 -> 2608.099910836514 -> 2609.4814058585134 -> 2610.9132686485136 -> 2612.432505994514 -> 2613.858271569514 -> 2615.216629178514
- **graph_active**: 变化 0 次；序列 T
- **nav2_connected**: 变化 0 次；序列 T
- **nav2_err**: 变化 0 次；序列 connect:[Errno 111] Connection refused
- **nav2_msg**: 变化 0 次；序列 15
- **nav2_rej**: 变化 0 次；序列 0
- **nav2_age**: 变化 0 次；序列 -

## 结论要点

- 帧数=60，t=0..85 s
- loc_valid=true 53/60；nav2_connected=true 60/60
- detail 分布：{"Lookup would require extrapolation into the future.  Requested time 1517157745.569755077 but the latest data is at time 1517157744.974634886, when looking up transform from frame [base_link] to frame [map]": 1, "Lookup would require extrapolation into the future.  Requested time 1517157746.872728109 but the latest data is at time 1517157746.268846989, when looking up transform from frame [base_link] to frame [map]": 1, "Lookup would require extrapolation into the future.  Requested time 1517157748.272752047 but the latest data is at time 1517157747.672204971, when looking up transform from frame [base_link] to frame [map]": 1, "Lookup would require extrapolation into the future.  Requested time 1517157749.572478056 but the latest data is at time 1517157748.969352007, when looking up transform from frame [base_link] to frame [map]": 1, "null": 55, "Lookup would require extrapolation into the future.  Requested time 1517157752.468769073 but the latest data is at time 1517157751.869518042, when looking up transform from frame [base_link] to frame [map]": 1}