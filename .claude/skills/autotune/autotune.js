const { spawn } = require('child_process');
const path = require('path');

module.exports.metadata = {
  name: 'autotune',
  description: '自动寻找最佳的底盘 PID 参数 (通过 SWD 内存直读)。',
};

module.exports.handler = async function() {
  console.log(`🚀 准备启动自动调参脚本 (SWD模式)... \n⚠️ 请确保机器人已架空，以免发生危险！\n`);

  return new Promise((resolve, reject) => {
    // 调用指定的 Python 解释器
    const pythonExe = 'C:/Users/44300/AppData/Local/Programs/Python/Python312/python.exe';
    const pythonScript = path.resolve('C:/Users/44300/Desktop/rm2026/half-wheel-infantry/.claude/autotune_core.py');
    const process = spawn(pythonExe, [pythonScript]);

    let output = '';

    // 将 Python 的输出实时打印到控制台
    process.stdout.on('data', (data) => {
      const text = data.toString();
      output += text;
      console.log(text.trimEnd());
    });

    process.stderr.on('data', (data) => {
      const text = data.toString();
      output += text;
      console.error(text.trimEnd());
    });

    process.on('close', (code) => {
      if (code === 0) {
        resolve(`自动调参完成！\n详情请查看上方输出。`);
      } else {
        reject(new Error(`调参脚本异常退出，退出码: ${code}\n输出日志: ${output}`));
      }
    });
  });
}
