# ConfigAPI Pipeline Test

This tool loads all config kinds that are available for a customer via the InOrbit CLI, then fetches every kind’s config (excluding a few ignored kinds) and saves each under a folder `{kind}/` containing `{kind}.yaml` and a `README.md` with a link to the docs.

It uses `inorbit list kinds` to discover kinds and, for each (except ignored ones), runs `inorbit get config --kind {kind} --all --yaml` and writes the result to `path/{kind}/{kind}.yaml`. Ignored kinds: `VDA5050LayoutDefinition`, `NotificationChannel.GoogleChat`, `NotificationChannel.Email`.

## Prerequisites

- Python 3.x
- Access to InOrbit CLI credentials

## Setup Instructions

### Step 1: Configure Environment Variables

1. Copy the `.env.example` file and rename it to `.env`:
   ```bash
   cp .env.example .env
   ```

2. Open the `.env` file and set your InOrbit CLI API key:
   - `INORBIT_CLI_API_KEY`: Your InOrbit API key

### Step 2: Run the Script

Execute the run script with the directory where config YAML files will be saved:
```bash
./run.sh path/
```
This will list all kinds with `inorbit list kinds`, then for each kind (except the ignored ones) run `inorbit get config --kind {kind} --all --yaml` and save the output to `path/{kind}/{kind}.yaml`, plus a `path/{kind}/README.md` with a link to the documentation.

### Example: get all config kinds into localdump/configs
1. Example `.env` file:
   ```env
   INORBIT_CLI_API_KEY=your_api_key
   ```
2. Run:
```bash
./run.sh localdump/configs
```