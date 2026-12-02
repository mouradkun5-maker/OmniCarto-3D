import React, { useEffect, useState } from "react";
import { ArrowUp, FileText, Folder, X } from "lucide-react";
import { apiClient, type FsEntry } from "../services/apiClient";

interface FileBrowserModalProps {
  open: boolean;
  title: string;
  allowDirectories?: boolean;
  filterExts?: string[];
  onSelect: (path: string) => void;
  onClose: () => void;
}

export const FileBrowserModal: React.FC<FileBrowserModalProps> = ({
  open,
  title,
  allowDirectories = true,
  filterExts,
  onSelect,
  onClose,
}) => {
  const [currentPath, setCurrentPath] = useState<string>("");
  const [entries, setEntries] = useState<FsEntry[]>([]);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);

  const loadDir = async (dirPath?: string) => {
    setLoading(true);
    setError(null);
    try {
      const res = await apiClient.browseFs(dirPath || undefined);
      setCurrentPath(res.path);
      setEntries(res.entries);
    } catch (err) {
      setError(err instanceof Error ? err.message : String(err));
    } finally {
      setLoading(false);
    }
  };

  useEffect(() => {
    if (open) {
      void loadDir("");
    }
  }, [open]);

  if (!open) return null;

  const filtered = entries.filter((e) => {
    if (e.is_dir) return true;
    if (!filterExts || filterExts.length === 0) return true;
    const lower = e.name.toLowerCase();
    return filterExts.some((ext) => lower.endsWith(ext.toLowerCase()));
  });

  const goParent = () => {
    if (!currentPath) return;
    const idx = currentPath.lastIndexOf("/");
    if (idx <= 0) {
      void loadDir("");
    } else {
      const parent = currentPath.slice(0, idx);
      loadDir(parent).catch(() => void loadDir(""));
    }
  };

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/65 backdrop-blur-sm">
      <div className="flex h-[520px] w-[620px] flex-col rounded-xl border border-[#1E293B] bg-[#111822] shadow-2xl">
        <div className="flex items-center justify-between border-b border-[#1E293B] px-4 py-3">
          <div>
            <h3 className="text-sm font-bold text-slate-100">{title}</h3>
            <div className="tabular-mono mt-0.5 text-[11px] text-slate-400">
              {currentPath || "白名单根目录 (OMNICARTO_DATA_ROOTS)"}
            </div>
          </div>
          <button
            onClick={onClose}
            className="rounded p-1 text-slate-400 hover:bg-slate-800 hover:text-slate-100"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <div className="flex items-center justify-between border-b border-[#1E293B] bg-[#0B1017] px-4 py-2 text-xs">
          <div className="flex items-center gap-2">
            <button
              onClick={() => void loadDir("")}
              className="rounded border border-[#1E293B] px-2 py-1 text-slate-300 hover:bg-slate-800"
            >
              根目录
            </button>
            <button
              disabled={!currentPath}
              onClick={goParent}
              className="flex items-center gap-1 rounded border border-[#1E293B] px-2 py-1 text-slate-300 hover:bg-slate-800 disabled:opacity-40"
            >
              <ArrowUp className="h-3.5 w-3.5" />
              上级目录
            </button>
          </div>
          {allowDirectories && currentPath && (
            <button
              onClick={() => {
                onSelect(currentPath);
                onClose();
              }}
              className="rounded bg-sky-600 px-3 py-1 font-medium text-white hover:bg-sky-500"
            >
              选择当前目录
            </button>
          )}
        </div>

        <div className="min-h-0 flex-1 overflow-y-auto p-2">
          {error && (
            <div className="mb-2 rounded border border-red-500/40 bg-red-950/30 p-2 text-xs text-red-300">
              {error}
            </div>
          )}
          {loading ? (
            <div className="py-12 text-center text-xs text-slate-500">
              正在读取目录...
            </div>
          ) : filtered.length === 0 ? (
            <div className="py-12 text-center text-xs text-slate-500">
              该目录下无匹配项
            </div>
          ) : (
            <div className="space-y-1">
              {filtered.map((entry) => (
                <div
                  key={entry.path}
                  className="flex items-center justify-between rounded-md border border-transparent px-3 py-2 text-xs hover:border-[#1E293B] hover:bg-[#16202E]"
                >
                  <button
                    onClick={() => {
                      if (entry.is_dir) {
                        void loadDir(entry.path);
                      } else {
                        onSelect(entry.path);
                        onClose();
                      }
                    }}
                    className="flex min-w-0 flex-1 items-center gap-2.5 text-left"
                  >
                    {entry.is_dir ? (
                      <Folder className="h-4 w-4 shrink-0 text-amber-400" />
                    ) : (
                      <FileText className="h-4 w-4 shrink-0 text-sky-400" />
                    )}
                    <span className="truncate font-medium text-slate-200">
                      {entry.name}
                    </span>
                  </button>
                  <div className="flex items-center gap-2">
                    {!entry.is_dir && entry.size_bytes !== undefined && (
                      <span className="tabular-mono text-[11px] text-slate-500">
                        {entry.size_bytes > 1048576
                          ? `${(entry.size_bytes / 1048576).toFixed(1)} MB`
                          : `${(entry.size_bytes / 1024).toFixed(1)} KB`}
                      </span>
                    )}
                    {entry.is_dir && allowDirectories && (
                      <button
                        onClick={() => {
                          onSelect(entry.path);
                          onClose();
                        }}
                        className="rounded border border-sky-500/40 bg-sky-500/15 px-2 py-0.5 text-[11px] text-sky-300 hover:bg-sky-500/25"
                      >
                        选此目录
                      </button>
                    )}
                  </div>
                </div>
              ))}
            </div>
          )}
        </div>
      </div>
    </div>
  );
};
