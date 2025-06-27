Import("env")
import subprocess
import os

def format_code(source, target, env):
    """Format code using clang-format"""
    try:
        # Find all C/C++ files
        for root, dirs, files in os.walk("src"):
            for file in files:
                if file.endswith(('.c', '.cpp', '.h', '.hpp')):
                    file_path = os.path.join(root, file)
                    subprocess.run(['clang-format', '-i', file_path], check=True)
        
        for root, dirs, files in os.walk("lib"):
            for file in files:
                if file.endswith(('.c', '.cpp', '.h', '.hpp')):
                    file_path = os.path.join(root, file)
                    subprocess.run(['clang-format', '-i', file_path], check=True)
        
        print("Code formatting completed successfully!")
    except subprocess.CalledProcessError:
        print("Error: clang-format not found or failed")
    except Exception as e:
        print(f"Error formatting code: {e}")

# Register the format target
env.AddCustomTarget("format", None, format_code, title="Format Code", description="Format all C/C++ files using clang-format")