#### Headless, CPU-only image for SoftRobots.DesignOptimization (RAL 2023,
#### "An Open Source Design Optimization Toolbox Evaluated on a Soft Finger").
####
#### Stack: Ubuntu 20.04 (Python 3.8, as required by the SofaPython3 binaries), the official
#### SOFA v22.12.00 Linux binary release (ships SofaPython3, SoftRobots, SoftRobots.Inverse,
#### STLIB), gmsh 4.11.1 and optuna 2.10.0 as pinned in the README. No GPU is needed.
####
#### Build (from the repository root, ~370 MB SOFA download):
####   docker build -t osrr/sofadefrost__softrobots.designoptimization:demo .
####
#### Run the headless demo (SensorFinger, optimization problem 0: gmsh mesh generation +
#### SOFA FEM simulation of the baseline design, a one-at-a-time sensitivity analysis, then an
#### NSGA-II design optimization with optuna (100 trials = 2 generations of 50, ~15 min on
#### 3 CPUs); prints "[demo] RESULT: PASS|FAIL" and exits 0|1):
####   docker run --rm --name osrr_sdo --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
####     osrr/sofadefrost__softrobots.designoptimization:demo
#### Options (environment variables, see docker/demo/run_demo.py):
####   -e DEMO_MODEL=SensorFinger  -e DEMO_OP=0  -e DEMO_N_ITER=100
####   -e DEMO_SA=0 (skip the one-at-a-time sensitivity analysis, 2 samples per variable, ~2 min)
####   -e DEMO_OUTPUT_DIR=/out (keep meshes and the optuna sqlite DB; default: a temp dir)
####
#### Any toolbox command can be run headless with -np (no plots); docker/demo/sdo_main.py runs
#### main.py with the gmsh-hang fix (plain `python3 main.py ...` also works), e.g.:
####   docker run --rm -it --name osrr_sdo_sh -e NVIDIA_VISIBLE_DEVICES=void \
####     osrr/sofadefrost__softrobots.designoptimization:demo bash
####   cp -r /opt/sdo ~/sdo && cd ~/sdo && python3 /opt/sdo/docker/demo/sdo_main.py -n SensorFinger -op 0 -o -ni 10 -np
#### The SOFA GUI commands (-sd) need an X display (-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix).
FROM ubuntu:20.04

ARG DEBIAN_FRONTEND=noninteractive
ARG SOFA_VERSION=v22.12.00
ARG SOFA_SHA256=130a8c490cfac800c45b3f80ccc1d95869c3abaf7ef98662ff69af2cbf3ac696

RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl unzip locales \
        python3.8 python3-pip libpython3.8 \
        libgl1 libglu1-mesa libegl1 libopengl0 libglib2.0-0 libxrender1 libxcursor1 \
        libxft2 libxinerama1 libxext6 libxi6 libxrandr2 libsm6 libice6 libfontconfig1 \
        libfreetype6 libxkbcommon0 libdbus-1-3 libnss3 libasound2 libxcomposite1 \
        libxdamage1 libxtst6 libxss1 libgomp1 libzstd1 libopenblas-base \
    && rm -rf /var/lib/apt/lists/* \
    && locale-gen en_US.UTF-8

# Official SOFA binary release (includes SofaPython3, SoftRobots, STLIB plugins).
RUN curl -fsSL -o /tmp/sofa.zip \
        "https://github.com/sofa-framework/sofa/releases/download/${SOFA_VERSION}/SOFA_${SOFA_VERSION}_Linux.zip" \
    && echo "${SOFA_SHA256}  /tmp/sofa.zip" | sha256sum -c - \
    && unzip -q /tmp/sofa.zip -d /opt \
    && mv /opt/SOFA_${SOFA_VERSION}_Linux /opt/sofa \
    && rm /tmp/sofa.zip

ENV SOFA_ROOT=/opt/sofa \
    PYTHONPATH=/opt/sofa/plugins/SofaPython3/lib/python3/site-packages:/opt/sofa/plugins/STLIB/lib/python3/site-packages:/opt/sofa/plugins/SoftRobots/lib/python3/site-packages \
    LD_LIBRARY_PATH=/opt/sofa/lib \
    MPLBACKEND=Agg \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    PYTHONUNBUFFERED=1

# Generation.py calls locale.setlocale(LC_ALL, 'en_US.UTF-8'), hence the locale above.
# Python dependencies, pinned to the versions of the paper's era (README: gmsh 4.11.1,
# optuna 2.10.0; optuna 2.10 needs SQLAlchemy < 2).
RUN python3 -m pip install --no-cache-dir \
        "numpy==1.23.5" "scipy==1.10.1" "gmsh==4.11.1" "optuna==2.10.0" "SQLAlchemy==1.4.49" \
        "cmaes==0.10.0" "plotly==5.18.0" "matplotlib==3.7.3" "pandas==1.5.3" "Jinja2==3.1.2"

# docker/demo/sdo_main.py wraps main.py with a fix for a hang when gmsh fails in the mesh
# generation subprocess (Models/BaseConfig.py run_with_timeout blocks on queue.get()).
COPY . /opt/sdo
RUN useradd -m -u 1000 sofa
USER sofa
WORKDIR /home/sofa
CMD ["python3", "/opt/sdo/docker/demo/run_demo.py"]
