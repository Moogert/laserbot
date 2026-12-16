<#
.SYNOPSIS
  Starts a lightweight local Robotics Spatial VLM on http://127.0.0.1:11434 for LaserBot's System-2 Scout Advisor.

.DESCRIPTION
  Hardware-tuned for HP Z820 (Dual Xeon E5-2670 32-thread Sandy Bridge AVX, Dual Quadro 4000 2GB Fermi):
    - Uses CPU/AVX quantized GGUF inference (`Qwen2.5-VL-3B-Instruct` or `moondream:1.8b`) via Ollama or `llama-server`
      so older Fermi GPUs (Compute Capability 2.0) never cause CUDA 12 crashes!
    - LaserBot's C++20 `operator_server` automatically detects port 11434 during `[Auto-Scan]` (`LIVE_LOCAL_VLM_11434`),
      uses its semantic object/azimuth/material hints to weight the 18-pose candidate dome, and STILL enforces
      deterministic 8-branch IK + 5-capsule collision + QBH fiber bend gates on every pose.
#>
param(
    [string]$Model = "qwen2.5vl:3b",
    [int]$Threads = 24
)

$ErrorActionPreference = "Stop"
$env:OLLAMA_NUM_PARALLEL = "1"
$env:OLLAMA_LLM_LIBRARY  = "cpu_avx"

if (Get-Command ollama -ErrorAction SilentlyContinue) {
    Write-Host "[VLM] Pulling / verifying compact spatial VLM '$Model' for 32-thread Xeon AVX..." -ForegroundColor Cyan
    ollama pull $Model
    Write-Host "[VLM] Serving OpenAI-compatible VLM endpoint on http://127.0.0.1:11434/v1/chat/completions" -ForegroundColor Green
    ollama serve
} else {
    Write-Warning "Ollama CLI not found on PATH. Install from https://ollama.com/download or run llama.cpp llama-server:"
    Write-Host "  llama-server.exe -m Qwen2.5-VL-3B-Instruct-Q4_K_M.gguf --mmproj mmproj-Qwen2.5-VL-3B-f16.gguf --host 127.0.0.1 --port 11434 -t $Threads" -ForegroundColor Yellow
}
