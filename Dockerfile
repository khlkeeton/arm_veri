# Reproducible verification environment for the ARMv7-M SoC project.
#
#   docker build -t armv7m-soc .
#   docker run --rm armv7m-soc
#
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        iverilog \
        gcc-arm-none-eabi \
        python3 \
        make \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /work
COPY . .

CMD ["./scripts/run_tests.sh"]