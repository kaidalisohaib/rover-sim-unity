using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Compilation;

namespace Rover.EditorTools
{
    /// <summary>Writes compiler messages to Logs/compile_errors.log (for command-line tools).</summary>
    [InitializeOnLoad]
    static class CompileErrorLog
    {
        const string LogPath = "Logs/compile_errors.log";

        static CompileErrorLog()
        {
            CompilationPipeline.compilationStarted += _ => { Directory.CreateDirectory("Logs"); File.WriteAllText(LogPath, "compiling\n"); };
            CompilationPipeline.assemblyCompilationFinished += (asm, msgs) =>
            {
                var errs = msgs.Where(m => m.type == CompilerMessageType.Error).Select(m => m.message).ToArray();
                if (errs.Length > 0) File.AppendAllLines(LogPath, errs);
            };
            CompilationPipeline.compilationFinished += _ => File.AppendAllText(LogPath, "done\n");
        }
    }
}
