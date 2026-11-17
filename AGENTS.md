# Robodog SLAM Web Interface

## Description

This is a project to create a web based SLAM interface for Lite3 robodog. The goal is to simplify SLAM process by providing shell command execution, point cloud display, saving, and visualization in a web based app. Do not read any sensitive files such as .env

## Tech Stack

- Next.js as web app framework
- TypeScript language
- Docker compose
- Bash shell execution via web app
- roslibjs to interface with ROS

## About ROS

ROS version used is ROS Noetic and the communication (publis, subscribe, service calls) will be bridged using rosbridge.

## About Shell Execution

The app must be able to execute user level shell command (ssh like). For security, everytime the tab is opened or refreshed, make the user login using username and password for the user to be accessed via ssh.

<!-- BEGIN:nextjs-agent-rules -->

## This is NOT the Next.js you know

This version has breaking changes — APIs, conventions, and file structure may all differ from your training data. Read the relevant guide in `node_modules/next/dist/docs/` (resolved from this file's directory; in monorepos the `next` package may not be visible from the repo root) before writing any code. Heed deprecation notices.

This block is written and re-added by `next dev` — verify at `node_modules/next/dist/server/lib/generate-agent-files.js`. Removing it from a diff only re-creates the uncommitted change; committing it with your work keeps the tree clean.

<!-- END:nextjs-agent-rules -->
