

Install FreeRTOS library (linux)
1. sudo apt update
2. sudo apt install git build-essential
3. git clone https://github.com/FreeRTOS/FreeRTOS.git --recurse-submodules

Check it works
4. cd FreeRTOS/FreeRTOS/Demo/Posix_GCC
5. make
6. ./build/posix_demo
tick counts should occur