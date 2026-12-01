"""Check imports, device access, runtime headers, NVRTC and a real GPU result."""
import json
import sys


def main():
    stage = "python_import"
    try:
        import numpy as np
        import cupy as cp
        stage = "device_access"
        count = cp.cuda.runtime.getDeviceCount()
        if count < 1:
            raise RuntimeError("No CUDA device visible to this process")
        device = cp.cuda.runtime.getDeviceProperties(0)
        stage = "nvrtc_compile_and_execute"
        # Explicitly include runtime headers to catch incomplete CUDA discovery.
        kernel = cp.ElementwiseKernel(
            "float32 x", "float32 y", "y = x * x + 3.0f;",
            "pct_runtime_headers_probe",
            preamble="#include <cuda_runtime.h>",
        )
        values = cp.arange(1024, dtype=cp.float32)
        actual = kernel(values).get()
        np.testing.assert_array_equal(actual, np.arange(1024, dtype=np.float32)**2 + 3)
        print(json.dumps(dict(
            status="PASS", python=sys.executable, cupy=cp.__version__,
            cupy_path=cp.__file__, device=device["name"].decode(),
            driver_api=cp.cuda.runtime.driverGetVersion(),
            cuda_runtime=cp.cuda.runtime.runtimeGetVersion(),
            runtime_headers=True, nvrtc_compilation=True, gpu_result_verified=True,
        ), ensure_ascii=False, indent=2))
        return 0
    except Exception as error:
        hint = (
            "请用 tools/pct_python tools/check_pct_gpu.py 加载项目隔离依赖。"
            if stage == "python_import" else
            "请在宿主机终端执行 nvidia-smi 和同一检查命令，以区分驱动故障与沙箱设备隔离；"
            "Codex 中的 GPU 检查需要获准访问宿主机设备的执行环境。"
            if stage == "device_access" else
            "设备已可见，但 CUDA 运行库、头文件或 NVRTC 编译失败；请保留具体错误排查。"
        )
        print(json.dumps(dict(status="FAIL", stage=stage, error=str(error), hint=hint),
                         ensure_ascii=False, indent=2), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
