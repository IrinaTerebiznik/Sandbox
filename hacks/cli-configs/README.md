Run FROM MAIN BRANCH using ~/Repos/GitHub/Sandbox/hacks/cli-configs/cli-pipeline-upload-pipeline.sh

This script will:
- Create a new branch
- Copy the updated CLI configs workflow file to .github/workflows
- Run the scraper from cli-scraper/ to populate the configs/ directory with all available config kinds
- Commit and push the changes