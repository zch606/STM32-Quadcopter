# STM32F4 驱动与 CMSIS 许可

本目录使用 [STSW-STM32065](https://www.st.com/en/embedded-software/stsw-stm32065.html) 的 STM32F4xx V1.8.1 组件。各文件保留其原有版权声明。以下说明仅适用于相应组件。

| 组件 | 许可及声明 |
| --- | --- |
| `FWLib/inc/`、`FWLib/src/` 与 `FWLib/` 下的配置和中断模板 | Copyright (c) 2016 STMicroelectronics. All rights reserved. 适用 [ST 软件包许可协议 SLA0048 Rev 6](ST-SLA0048.pdf)，包括其中的再分发条件、ST 器件使用限制及免责声明。 |
| `CMSIS/stm32f4xx.h`、`CMSIS/system_stm32f4xx.*` 与启动文件 | ST 的组件清单列为 BSD-3-Clause，许可全文见下方。 |
| `CMSIS/core_cm*.h` | ARM Limited。各文件内含原始版权声明、再分发条件及免责声明。ST 随包列出的 Cortex-M CMSIS 条款见下方附录 2。 |

原厂文件可查阅 [ST 软件包许可协议](https://www.st.com/resource/en/license_agreement/dm00218346.pdf) 和 [STM32F4 SPL 附加许可条款](https://www.st.com/resource/en/additional_license_terms/additional_license_terms_stm32f4_spl.html)。附录 1 列出组件与许可的对应关系，附录 2 为 ARM LEC-PRE-00489-V3.0。工程包含针对 STM32F401 的时钟、中断和外设配置调整。

## BSD 3-Clause License — STM32F4xx CMSIS

Copyright (c) 2016 STMicroelectronics.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
   this list of conditions and the following disclaimer.
2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.
3. Neither the name of the copyright holder nor the names of its contributors
   may be used to endorse or promote products derived from this software
   without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
