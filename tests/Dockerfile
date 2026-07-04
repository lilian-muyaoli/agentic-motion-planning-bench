FROM python:3.11-slim

RUN pip install --no-cache-dir numpy==1.26.4 pytest==8.2.0

WORKDIR /tests

# Verifier, baked-in world model + FK lib, and the private instances/oracle.
COPY world.py /tests/world.py
COPY lib /tests/lib
COPY verify_paths.py /tests/verify_paths.py
COPY instances.json /tests/instances.json
COPY oracle_paths.json /tests/oracle_paths.json
COPY run-tests.sh /tests/run-tests.sh

ENV PYTHONPATH=/tests
RUN chmod +x /tests/run-tests.sh
