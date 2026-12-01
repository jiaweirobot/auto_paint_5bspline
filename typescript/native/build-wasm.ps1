param([Parameter(Mandatory=$true)][string]$Emsdk,[string]$OsqpSource,[string]$EigenSource)
$ErrorActionPreference='Stop'
$nativeRoot=$PSScriptRoot
$buildRoot=Join-Path $nativeRoot '../../algorithm_review/wasm_build'
$toolchain=Join-Path $Emsdk 'upstream/emscripten/cmake/Modules/Platform/Emscripten.cmake'
$configureArgs=@('-S',$nativeRoot,'-B',$buildRoot,'-G','Ninja',"-DCMAKE_TOOLCHAIN_FILE=$toolchain",'-DCMAKE_BUILD_TYPE=Release','-DCMAKE_POLICY_VERSION_MINIMUM=3.5')
if($OsqpSource){$configureArgs+="-DOSQP_SOURCE_DIR=$OsqpSource"}
if($EigenSource){$configureArgs+="-DEIGEN_SOURCE_DIR=$EigenSource"}
cmake @configureArgs
if($LASTEXITCODE -ne 0){throw 'CMake configure failed'}
cmake --build $buildRoot --target hermite_osqp --parallel 4
if($LASTEXITCODE -ne 0){throw 'WebAssembly build failed'}
