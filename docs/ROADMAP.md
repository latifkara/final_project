# Roadmap

- [ ] Train / fine-tune a single-class UAV detector (e.g. an open drone dataset) and report mAP@0.5
- [ ] Replace the constant-speed rule with a PID or IBVS controller, compare in SITL
- [ ] Log (target pixel, command, vehicle pose, timestamps) to CSV for offline analysis
- [ ] Metrics: detection recall, tracking success rate, centre-pixel error RMS, end-to-end latency
- [ ] Ablation: detector only vs detector + MOSSE vs detector + KCF/CSRT
- [ ] Dockerised SITL setup so the experiments can be reproduced
- [ ] Write up results
