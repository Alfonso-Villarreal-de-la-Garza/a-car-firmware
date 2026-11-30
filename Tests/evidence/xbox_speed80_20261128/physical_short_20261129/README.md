# New short figure — 29 November 2026

The firmware reported **COMPLETE**, and the user confirmed that this belonged to the new figure after the earlier canceled attempt. The user estimated a final displacement of **approximately one or two inches**, equivalent to approximately **2.54–5.08 cm**. Physical heading error was not specified. This is one approximate observation, not a repeatability or precision qualification.

The first received COMPLETE sample placed the fused estimate **16.03 mm from the stored origin and −0.212° relative to the stored initial heading**. Subsequent control records showed all four wheel commands, measured speeds and outputs at zero, encoders valid, and no motor or driver fault. These internal errors and the user's physical estimate are separate results.

Only two short passive receiver windows were recorded: **21:58:30–21:58:50** and **21:59:53–21:59:58**, Mexico City time. They contain 21 valid, coherent navigation/path publications. There is a **62.989 s host recording gap**, and a maximum 8.937 s gap between received publications inside the first window. The autonomous start and most checkpoint transitions were missed; only checkpoint 2 has an independent phase-transition-and-proximity witness. COMPLETE is observed, but the full trajectory cannot be reconstructed.

The stored figure has four points and sides around 0.6 m. Maximum captured wheel speed was **15.903 revolutions per minute**, duty **13.8%**, and PID reference **8.425 revolutions per minute**; a navigation sample requested 16.683. These sparse turning samples do not demonstrate 264 revolutions per minute, 0.94 m/s or long-route performance. The firmware source is associated with the prior verified R3 deployment; the radio frames do not themselves attest its source hash.

The earlier user-reported near-obstacle attempt was canceled with B. It is not covered by these files, and no explanation of its trajectory is inferred from this successful short figure or the previous day's old GUI export.

Files:

- [Summary plot](partial_telemetry_summary.png) and [reproduction script](plot_partial_telemetry.py): discrete positions and observed wheel speeds, with capture gaps visible.
- [Evidence and source hashes](evidence.json): separate host intervals, raw binary hashes, control observations, internal errors, approximate physical result and limits.
- [Navigation samples](navigation_samples.csv): exact coherent fused samples relative to the first X, without interpolation.
- [Wheel samples](wheel_samples.csv): measured/reference/ramped speed and duty in each received publication.
- [Stored relative figure](planned_route_relative.csv): planned vertices in the internal encoder/IMU coordinate frame, not surveyed or geographic coordinates.

For plots, join samples only within the same `continuous_group`; leave the recording and packet gaps visible. The two binary captures equal their decoded logs byte for byte, but can begin midstream. Raw logs are kept locally under `captures/xbox_speed80_cancel_20261129/` and are not copied into this curated folder.
