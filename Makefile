.PHONY: wsl-build wsl-up wsl-down wsl-shell linux-build linux-up linux-down linux-shell

wsl-build:
	docker compose -f compose.yaml -f compose.wsl.yaml build

wsl-up:
	docker compose -f compose.yaml -f compose.wsl.yaml up

wsl-down:
	docker compose -f compose.yaml -f compose.wsl.yaml down

wsl-shell:
	docker compose -f compose.yaml -f compose.wsl.yaml run --rm lesson-urdf bash

linux-build:
	docker compose -f compose.yaml -f compose.linux.yaml build

linux-up:
	docker compose -f compose.yaml -f compose.linux.yaml up

linux-down:
	docker compose -f compose.yaml -f compose.linux.yaml down

linux-shell:
	docker compose -f compose.yaml -f compose.linux.yaml run --rm lesson-urdf bash
