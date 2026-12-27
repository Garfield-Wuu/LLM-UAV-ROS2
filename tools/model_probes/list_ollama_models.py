#!/usr/bin/env python3
"""
Test script to check if specific Ollama models are available on the remote server.
"""

import os
import json
import urllib.request
import urllib.error
import sys

def test_ollama_connection(host):
    """Test if we can connect to the Ollama server."""
    try:
        req = urllib.request.Request(
            f'{host}/api/tags',
            headers={'Accept': 'application/json'},
        )
        with urllib.request.urlopen(req, timeout=10) as resp:
            data = json.loads(resp.read())
        print(f"✅ Successfully connected to Ollama server at {host}")
        print(f"   Available models: {len(data.get('models', []))}")
        return True
    except Exception as e:
        print(f"❌ Failed to connect to Ollama server at {host}")
        print(f"   Error: {e}")
        return False

def check_model_exists(host, model_name):
    """Check if a specific model exists on the Ollama server."""
    try:
        req = urllib.request.Request(
            f'{host}/api/tags',
            headers={'Accept': 'application/json'},
        )
        with urllib.request.urlopen(req, timeout=10) as resp:
            data = json.loads(resp.read())

        models = [m.get('name', '') for m in data.get('models', [])]
        model_exists = any(model_name in m for m in models)

        if model_exists:
            print(f"✅ Model '{model_name}' is available")
            return True
        else:
            print(f"❌ Model '{model_name}' is NOT available")
            print(f"   Available models: {models}")
            return False

    except Exception as e:
        print(f"❌ Error checking model '{model_name}': {e}")
        return False

def test_model_inference(host, model_name, test_prompt="Hello, how are you?"):
    """Test if we can perform inference with a specific model."""
    try:
        payload = json.dumps({
            'model': model_name,
            'messages': [{'role': 'user', 'content': test_prompt}],
            'stream': False,
            'options': {'temperature': 0, 'num_predict': 100},
        }).encode()

        req = urllib.request.Request(
            f'{host}/api/chat',
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )

        with urllib.request.urlopen(req, timeout=30) as resp:
            result = json.loads(resp.read())

        print(f"✅ Model '{model_name}' inference successful")
        print(f"   Response length: {len(result.get('message', {}).get('content', ''))} characters")
        return True

    except Exception as e:
        print(f"❌ Model '{model_name}' inference failed")
        print(f"   Error: {e}")
        return False

def main():
    # Remote Ollama server
    host = os.environ.get('OLLAMA_HOST', 'http://127.0.0.1:11434').rstrip('/')

    print("Testing Ollama models on remote server...")
    print("=" * 50)

    # Test connection
    if not test_ollama_connection(host):
        print("Cannot proceed with model testing - connection failed")
        return

    # Test models
    models_to_test = [
        "qwen3:8b",
        "ministral-3:8b",
        "phi4-mini:3.8b",
        "qwen2.5-coder:7b"
    ]

    print("\nChecking model availability:")
    print("-" * 30)

    available_models = []
    for model in models_to_test:
        if check_model_exists(host, model):
            available_models.append(model)

    print("\nTesting inference capability:")
    print("-" * 30)

    for model in available_models:
        test_model_inference(host, model)

    print("\n" + "=" * 50)
    print("Test completed!")

    if available_models:
        print(f"Available models for your experiment: {', '.join(available_models)}")
    else:
        print("No models are currently available for testing")

if __name__ == "__main__":
    main()
