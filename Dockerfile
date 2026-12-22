# TransforMARS (ICRA 2026): fault-tolerant self-reconfiguration of modular aerial robots, headless demo.
#
#   docker build -t transformars:demo .
#   docker run --rm transformars:demo
#
# Keep the text, CSV and GIF outputs of the four cases:
#   mkdir -p results
#   docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/results:/results" -e OUT_DIR=/results transformars:demo
#
# The versions are those listed in the authors' .venv.zip (Python 3.13, Windows), installed from PyPI.
# The archive itself is not used.
FROM python:3.13-slim-bookworm

RUN pip install --no-cache-dir \
        numpy==2.3.3 scipy==1.15.3 matplotlib==3.9.3 pillow==11.3.0 \
        contourpy==1.3.3 cycler==0.12.1 fonttools==4.59.2 kiwisolver==1.4.9 \
        packaging==25.0 pyparsing==3.2.4 python-dateutil==2.9.0.post0 six==1.17.0

ENV MPLBACKEND=Agg PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 \
    OPENBLAS_NUM_THREADS=1

WORKDIR /opt/transformars
COPY *.py README.md ./
COPY output ./output
COPY docker/demo ./docker/demo

RUN useradd --create-home demo
USER demo

CMD ["python", "docker/demo/run_demo.py"]
