# Production Dockerfile for BLE RSSI Trilateration & Cloud Pipeline
FROM python:3.11-slim AS runtime

# Set environment flags
ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONPATH=/app

WORKDIR /app

# Install minimal OS dependencies if needed (e.g. for C-extensions/healthcheck)
RUN apt-get update && apt-get install -y --no-install-recommends \
    curl \
    && rm -rf /var/lib/apt/lists/*

# Create non-root system user for security
RUN groupadd -r appuser && useradd -r -g appuser -d /app -s /sbin/nologin appuser

# Install Python dependencies first for optimal Docker layer caching
COPY requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir --upgrade pip && \
    pip install --no-cache-dir -r /app/requirements.txt

# Copy application source code as an importable package so that the relative
# imports inside the modules resolve correctly.
COPY __init__.py /app/docker_trilateration/__init__.py
COPY config/ /app/docker_trilateration/config/
COPY filters/ /app/docker_trilateration/filters/
COPY models/ /app/docker_trilateration/models/
COPY solvers/ /app/docker_trilateration/solvers/
COPY mqtt/ /app/docker_trilateration/mqtt/
COPY cloud/ /app/docker_trilateration/cloud/
COPY tools/ /app/docker_trilateration/tools/
COPY pipeline.py /app/docker_trilateration/pipeline.py
COPY main.py /app/docker_trilateration/main.py

# Set proper ownership
RUN chown -R appuser:appuser /app

# Switch to unprivileged user
USER appuser

# Healthcheck verifying Python runtime is alive
HEALTHCHECK --interval=30s --timeout=5s --start-period=5s --retries=3 \
    CMD python -c "import sys; sys.exit(0)"

# Run service as a module so package-relative imports work
ENTRYPOINT ["python", "-m", "docker_trilateration.main"]
