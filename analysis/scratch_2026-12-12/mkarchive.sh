#!/bin/bash
set -e
A=/Users/sambhav/projects/scenic-drone-simulator-archive/2026-12-12
cd /Users/sambhav/projects/scenic-drone-simulator
tar -czf $A/results_all.tar.gz results
echo "results done $(date +%T)" >> $A/MAKE.log
tar -czf $A/scenic-run-v1_results.tar.gz -C ../scenic-run-v1 results
echo "run-v1 done $(date +%T)" >> $A/MAKE.log
tar -czf $A/media_docs_archive_dirs.tar.gz docs archive/delivery archive/midreport_old_versions archive/notes midreport finalreport CSE510___Project_Update.pdf 2>/dev/null || true
echo "media done $(date +%T)" >> $A/MAKE.log
(cd $A && shasum -a 256 *.tar.gz > SHA256SUMS)
echo "ALL DONE $(date +%T)" >> $A/MAKE.log
