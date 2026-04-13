#!/bin/bash
curl -s "https://api.github.com/search/issues?q=repo:probe-rs/probe-rs+defmt" | jq '.items[0:5] | .[] | .title'
