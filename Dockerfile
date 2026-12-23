# 7DGCG (ICRA 2025): 7-DoF grasps for a target object from one RGB-D view. Headless offline test, CPU only.
#
# Build:  docker build -t 7dgcg .
# Demo:   docker run --rm 7dgcg
#         (scripts/7dgcg_offline.py on the two bundled scenes, then 20 seeds per scene; about 1 minute on 2 CPUs)
# Keep the pictures and the table (the folder must be writable by uid 1000):
#         docker run --rm -v "$PWD/results:/results" -e GCG_RESULTS=/results 7dgcg
# All labelled objects of both scenes:   docker run --rm 7dgcg --objects all
# Your own box (scene, x1,y1,x2,y2):     docker run --rm 7dgcg --box 1 443,210,515,333
#
# No upstream file is changed: docker/demo.py answers the mouse window with a given 2D box
# and saves the Open3D window to a PNG file.
FROM python:3.8-slim-bookworm

RUN apt-get update && apt-get install -y --no-install-recommends \
        tini xvfb xauth libgl1 libgl1-mesa-dri libegl1 libgomp1 libx11-6 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Versions of requirements.txt; CPU build of Open3D and headless build of OpenCV
RUN pip install --no-cache-dir --retries 10 --timeout 60 numpy==1.23.0 scipy==1.10.1 PyYAML==6.0 \
        opencv-contrib-python-headless==4.8.0.74
RUN pip install --no-cache-dir --retries 10 --timeout 60 open3d-cpu==0.18.0

COPY . /opt/7dgcg
RUN useradd -m -u 1000 demo
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 LIBGL_ALWAYS_SOFTWARE=1 \
    OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
WORKDIR /home/demo
USER demo
# xvfb-run waits for a signal that it does not get as process 1: tini goes first
ENTRYPOINT ["tini", "--", "xvfb-run", "-a", "-s", "-screen 0 1920x1080x24", "python", "/opt/7dgcg/docker/demo.py"]
CMD []
