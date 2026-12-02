import React from "react";
import { AlertCircle, CheckCircle2, Info, X } from "lucide-react";
import { useStudioStore } from "../store/useStudioStore";

export const ToastContainer: React.FC = () => {
  const toasts = useStudioStore((s) => s.toasts);
  const dismissToast = useStudioStore((s) => s.dismissToast);

  if (toasts.length === 0) return null;

  return (
    <div className="pointer-events-none fixed bottom-4 right-4 z-50 flex flex-col gap-2">
      {toasts.map((t) => {
        const cls =
          t.level === "success"
            ? "border-emerald-500/40 bg-[#111822]/95 text-emerald-300"
            : t.level === "error"
              ? "border-red-500/50 bg-[#111822]/95 text-red-300"
              : t.level === "warning"
                ? "border-amber-500/40 bg-[#111822]/95 text-amber-300"
                : "border-sky-500/40 bg-[#111822]/95 text-sky-300";

        return (
          <div
            key={t.id}
            className={`pointer-events-auto flex w-80 items-start gap-2.5 rounded-lg border px-3 py-2.5 shadow-2xl backdrop-blur ${cls}`}
          >
            {t.level === "success" ? (
              <CheckCircle2 className="mt-0.5 h-4 w-4 shrink-0" />
            ) : t.level === "error" ? (
              <AlertCircle className="mt-0.5 h-4 w-4 shrink-0" />
            ) : (
              <Info className="mt-0.5 h-4 w-4 shrink-0" />
            )}
            <div className="min-w-0 flex-1 text-xs">
              <div className="font-semibold">{t.title}</div>
              {t.detail && (
                <div className="mt-0.5 break-words text-[11px] text-slate-400">
                  {t.detail}
                </div>
              )}
            </div>
            <button
              onClick={() => dismissToast(t.id)}
              className="text-slate-500 hover:text-slate-200"
            >
              <X className="h-3.5 w-3.5" />
            </button>
          </div>
        );
      })}
    </div>
  );
};
