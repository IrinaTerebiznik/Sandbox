#!/bin/bash

git pull 
git checkout -b Irina/cli-config-pipeline
cp ~/Downloads/INORBIT/cli-configs-updated.yml .github/workflows
git add .
git commit -m "added cli config pipeline file."

# Fill up the repo with scraped configs
mkdir -p configs
cd cli-scraper
./run.sh ../configs
cd ..
git add configs/
git commit -m "added scraped configs using scraper."

git push --set-upstream origin Irina/cli-config-repo-fill-up
