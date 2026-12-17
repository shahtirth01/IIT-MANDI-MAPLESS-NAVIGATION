# Implementation notes

The [simulation record](simulation/PAPER_DIFFERENCES.md) covers terrain generation, sensor models, recovery and evaluation against the supplied manuscript. The [Align development record](mentorpi/PAPER_DIFFERENCES.md) is preserved byte for byte with the lab archive. Later entries supersede earlier profiles. See the [current hardware limits](mentorpi/README.md) for the frozen configuration.

| Paper section | MentorPi implementation | Scope and evidence |
|---|---|---|
| II and III.A, equations 1–7 | A sparse Gaussian process models planar laser directions. KL divergence controls updates. | The 2D scanner cannot measure terrain elevation, pitch feasibility or drop-offs. |
| III.B, equations 8–10 | Candidate subgoals come from visible sectors. On sparse selection failure, Align searches the existing 2° bins within qualified sectors. | The fallback keeps clearance and visibility checks. Synthetic pose comparisons evaluate one decision at a time. |
| III.C and IV, equations 11–14 | A sampled predictive controller commands forward speed and yaw. It can reuse up to three controls from a solve. | Lateral commands are disabled on the Mecanum platform. Hardware evidence covers one successful box detour. |
| Platform integration | Align estimates translation from the initial scan and yaw from the IMU. When overlap fails it can retry registration with the last accepted angular correction. | The reference remains fixed. The successful run does not isolate which change enabled completion. |
| Lab evaluation | The relay enforces expiring commands. A bounded pause can restart automatically. Goal completion uses a 4 cm position tolerance. | The [trial](mentorpi/TRIAL.md) reports estimated position. It does not establish a stopping distance or safety guarantee. |
