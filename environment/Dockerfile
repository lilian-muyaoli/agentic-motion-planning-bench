FROM python:3.11-slim

RUN pip install --no-cache-dir numpy==1.26.4 scipy==1.13.1

WORKDIR /app

# World model (collision model + FK link geometry) and the public instances.
# The verifier and the oracle are NOT included here.
COPY world.py /app/world.py
COPY lib /app/lib
COPY instances.json /app/instances.json

ENV PYTHONPATH=/app
RUN mkdir -p /output
