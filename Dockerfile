#### Headless, CPU-only replication image for drake_ddp
#### (Kurtz & Lin, "Contact-Implicit Trajectory Optimization with Hydroelastic Contact and iLQR", IROS 2022).
####
#### Ubuntu 22.04 + Python 3.10 + pip `drake==1.29.0` (the version the last upstream commit targets).
#### No GPU, no ROS. The upstream scripts end in an infinite visualizer playback loop and publish to
#### Meldis over LCM; docker/run_example.py executes each script up to its "Playback" section with
#### optional parameter overrides, and LCM is redirected to an in-process queue (LCM_DEFAULT_URL=memq://).
####
#### Build (from the repository root):
####   docker build --progress=plain -t osrr/vincekurtz__drake_ddp:demo .
####
#### Default demo (prints "[demo] RESULT: PASS|FAIL"; ~10-20 min on 3 cores):
####   docker run --rm --cpus=3 --name osrr_drake_ddp osrr/vincekurtz__drake_ddp:demo
####   steps (docker/run_demo.sh): pendulum/cart-pole iLQR vs direct transcription (SQP baseline),
####   cart-pole-with-wall hydroelastic modulus sweep (paper Fig. 2), Kinova Gen3 "side" (left)
####   whole-arm ball push (paper Sec. IV-B), one 0.2 s Mini Cheetah iLQR solve (paper Sec. IV-A).
####   -e DEMO_KINOVA="side forward lift"  to run all three Kinova scenarios (forward/lift take longer).
####   -e DEMO_SKIP_CHEETAH=1  to skip the quadruped; -e DEMO_CHEETAH_RESOLVES=100 for the paper setting (slow).
####   RESULT reflects pipeline checks; "[claim] MET/NOT MET" lines and "PAPER CLAIMS MET: k/n" compare with the paper.
####
#### Single example with overrides:
####   docker run --rm --cpus=3 osrr/vincekurtz__drake_ddp:demo \
####     python3 docker/run_example.py cart_pole_with_wall.py hydroelastic_modulus=1e5
####
#### Visualization: run Meldis on the host (python -m pydrake.visualization.meldis) and start the
#### container with --network host -e LCM_DEFAULT_URL= and the original script, e.g. `python3 kinova_gen3.py`.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive PYTHONUNBUFFERED=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-pip procps libx11-6 libsm6 libxt6 libglib2.0-0 libgl1 libegl1 libgomp1 && \
    rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir drake==1.29.0 "numpy<2"

ENV LCM_DEFAULT_URL=memq://
WORKDIR /drake_ddp
COPY . /drake_ddp
CMD ["bash", "docker/run_demo.sh"]
