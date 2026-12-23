"""Reading a Klipper config the way Klipper does, and the one-line edits the
installer makes to printer.cfg / moonraker.conf.

Klipper reads printer.cfg with configparser (inline comments after
whitespace, options lowercase, indented continuation lines), inlines every
[include PATH] where it stands (relative to the including file, globs
sorted), and keeps the SAVE_CONFIG block (#*# lines after the marker) as a
separate set of sections. Sections of the same name merge, the later value
of an option wins.
"""
import configparser
import glob
import os
import re

MARKER_START = "#*# <-"
# the comment above an added include: remove_line finds the pair by it
TAG = "# FreeTheBeam (sh install.sh; sh install.sh uninstall removes it)"
HEADER = re.compile(r"^\[([^\]]+)\]")


def _key(name):
    return " ".join(name.split()).lower()


class Config:
    def __init__(self):
        self.sections = {}      # display name -> {option: value}
        self.origin = {}        # display name -> first file
        self.files = []
        self.missing = []
        self.errors = []
        self.saved = {}
        self._names = {}        # key -> display name
        self._files = {}        # key -> every file that has the section
        self._runs = []         # (name, file, [(option, value)]) as read

    def _section(self, name, path):
        k = _key(name)
        fl = self._files.setdefault(k, [])
        if path not in fl:
            fl.append(path)
        if k not in self._names:
            self._names[k] = name
            self.sections[name] = {}
            self.origin[name] = path
        return self.sections[self._names[k]]

    def add(self, name, path, items):
        """[name]'s options as read from path (later values win)."""
        items = list(items)
        self._section(name, path).update(items)
        self._runs.append((name, path, items))

    def only(self, keep):
        """The config as if only the files keep(path) is true for had been
        read: their sections merged in the same order. The SAVE_CONFIG
        values and the errors stay; files and missing are filtered too."""
        c = Config()
        c.files = [f for f in self.files if keep(f)]
        c.missing = [f for f in self.missing if keep(f)]
        c.errors = list(self.errors)
        c.saved = dict((k, dict(v)) for k, v in self.saved.items())
        for name, path, items in self._runs:
            if keep(path):
                c.add(name, path, items)
        return c

    def has(self, name):
        return _key(name) in self._names

    def section(self, name):
        k = _key(name)
        return self.sections[self._names[k]] if k in self._names else None

    def get(self, section, option, default=None):
        s = self.section(section)
        if s is None:
            return default
        return s.get(option.lower(), default)

    def defined_in(self, name):
        """Every file with a [name] section, in reading order."""
        return list(self._files.get(_key(name), []))

    def names(self, prefix=""):
        """Section names starting with prefix (case ignored)."""
        p = _key(prefix)
        return [n for n in self.sections if _key(n).startswith(p)]

    def macros(self):
        return set(" ".join(n.split()[1:]).upper()
                   for n in self.names("gcode_macro "))


def _split_autosave(text):
    """(config part, SAVE_CONFIG part without the #*# prefixes)."""
    lines = text.splitlines(True)
    for i, ln in enumerate(lines):
        if ln.startswith(MARKER_START):
            body = []
            for s in lines[i + 1:]:
                if s.startswith("#*#"):
                    body.append(s[3:].lstrip(" ") if s[3:4] == " " else s[3:])
            # Klipper's own header lines come before the first section
            while body and not HEADER.match(body[0]):
                body.pop(0)
            return "".join(lines[:i]), "".join(body)
    return text, ""


def _parser():
    cp = configparser.RawConfigParser(
        strict=False, inline_comment_prefixes=("#", ";"),
        interpolation=None)
    return cp


def _parse_text(cfg, text, path, depth, autosave=True):
    if depth > 20:
        cfg.errors.append("%s: includes nested too deep" % (path,))
        return
    if autosave:
        main, saved = _split_autosave(text)
        if saved:
            cp = _parser()
            try:
                cp.read_string(saved, source=path)
                for s in cp.sections():
                    cfg.saved.setdefault(s, {}).update(cp.items(s))
            except configparser.Error as e:
                cfg.errors.append("%s (SAVE_CONFIG block): %s" % (path, e))
    else:
        main = text
    # split into runs between [include] lines, so that includes are
    # inlined where they stand (later values win, like Klipper)
    run = []
    here = os.path.dirname(path)

    def flush():
        if not run:
            return
        cp = _parser()
        try:
            cp.read_string("".join(run), source=path)
        except configparser.Error as e:
            cfg.errors.append("%s: %s" % (path, " ".join(str(e).split())))
            del run[:]
            return
        for s in cp.sections():
            cfg.add(s, path, cp.items(s))
        del run[:]
    for ln in main.splitlines(True):
        m = HEADER.match(ln)
        if m and m.group(1).split()[0].lower() == "include" \
                and len(m.group(1).split()) > 1:
            flush()
            pat = m.group(1).split(None, 1)[1].strip()
            full = os.path.join(here, os.path.expanduser(pat))
            if glob.has_magic(full):
                for f in sorted(glob.glob(full)):
                    _read_file(cfg, f, depth + 1)
            elif os.path.exists(full):
                _read_file(cfg, full, depth + 1)
            else:
                cfg.missing.append(full)
            continue
        run.append(ln)
    flush()


def _read_file(cfg, path, depth):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError as e:
        cfg.errors.append("%s: %s" % (path, e))
        return
    cfg.files.append(path)
    # only printer.cfg has a SAVE_CONFIG block; Klipper reads it there
    _parse_text(cfg, text, path, depth, autosave=(depth == 0))


def read_config(path):
    """The merged config of printer.cfg at path (see Config)."""
    cfg = Config()
    _read_file(cfg, path, 0)
    return cfg


def _nl(text):
    return "\r\n" if "\r\n" in text else "\n"


def _has_line(text, line):
    want = " ".join(line.split())
    return any(" ".join(ln.split()) == want for ln in text.splitlines())


def add_include(text, line):
    """text with line (an [include ...]) added after a tag comment: before
    the SAVE_CONFIG marker if there is one, else at the end. Unchanged if
    the line is already there."""
    if _has_line(text, line):
        return text
    nl = _nl(text)
    block = TAG + nl + line + nl
    lines = text.splitlines(True)
    for i, ln in enumerate(lines):
        if ln.startswith(MARKER_START):
            head = "".join(lines[:i])
            # SAVE_CONFIG writes a blank line before its marker: keep one
            # between the include and the marker
            if head.endswith(nl + nl) or head == "":
                return head + block + nl + "".join(lines[i:])
            return head + nl + block + "".join(lines[i:])
    if text and not text.endswith("\n"):
        # (no blank line here: remove_line tells this shape from the next)
        return text + nl + block
    if text:
        return text + nl + block
    return block


def remove_line(text, line):
    """text without what add_include(text, line) added; after the user's own
    edits around it, without the tag and the line at least."""
    nl = _nl(text)
    block = TAG + nl + line + nl
    i = text.find(block)
    while i >= 0:
        head, tail = text[:i], text[i + len(block):]
        # the text add_include started from: the one that gives this text
        for cut_head in (0, len(nl), 2 * len(nl)):
            for cut_tail in (0, len(nl)):
                if cut_head > len(head) or not head.endswith(
                        nl * (cut_head // len(nl))):
                    continue
                if cut_tail and not tail.startswith(nl):
                    continue
                c = head[:len(head) - cut_head] + tail[cut_tail:]
                if add_include(c, line) == text:
                    return c
        i = text.find(block, i + 1)
    want = " ".join(line.split())
    return "".join(ln for ln in text.splitlines(True)
                   if ln.rstrip("\r\n") != TAG
                   and " ".join(ln.split()) != want)


def split_sections(text):
    """[(section name or None, chunk)]: chunks of text that join back to it,
    each section's chunk starting with the comment lines right above its
    header (blank lines stay with the chunk before)."""
    lines = text.splitlines(True)
    heads = [i for i, ln in enumerate(lines) if HEADER.match(ln)]
    starts = []
    for h in heads:
        s = h
        while s > 0 and lines[s - 1].lstrip().startswith(("#", ";")) \
                and lines[s - 1].strip() and (not starts or s - 1 >=
                                              starts[-1][0] + 1):
            s -= 1
        starts.append((s, HEADER.match(lines[h]).group(1).strip()))
    out = []
    first = starts[0][0] if starts else len(lines)
    if first > 0 or not starts:
        out.append((None, "".join(lines[:first])))
    for j, (s, name) in enumerate(starts):
        e = starts[j + 1][0] if j + 1 < len(starts) else len(lines)
        out.append((name, "".join(lines[s:e])))
    return out
