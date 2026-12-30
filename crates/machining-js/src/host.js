// The host side of a post script: the functions a post may call (write, block, comment, fmt,
// modal, property, error) and the driver that turns a program into calls of the post's event
// functions. Runs inside the sandbox before the post script; written for this crate.
//
// Nothing here touches the machine the code runs on: no files, no network, no clock.
(function (global) {
  "use strict";

  var H = {
    cfg: { maxLines: 0, maxBytes: 0, props: {} },
    lines: [],
    bytes: 0,
    lineNo: null,
    lineStep: 1,
    comment: null,
    decimals: 3,
    modals: [],
    ev: {},
    program: null,
    tool: null,
    rpm: null,
    coolant: "off",
    lastOp: null,
    post: null,
    mills: true,
    turns: false,
    group: null,
    marks: [],
    drivenRpm: null,
  };

  var EVENTS = [
    "onProgramStart", "onOperationStart", "onToolChange", "onSpindle", "onCoolant",
    "onRapid", "onLinear", "onArc", "onTurnArc", "onThread", "onSpindleCss", "onDwell", "onCompensation", "onOrientation", "onSpindleReverse", "onCycle", "onMeasure", "onDrivenStart", "onDrivenEnd", "onDrivenSpeed", "onTechnology", "onOperationEnd", "onProgramEnd",
  ];

  // ---- determinism: a post must give the same text every time -------------------------------
  var seed = 123456789;
  Math.random = function () {
    seed = (Math.imul(seed, 1103515245) + 12345) & 0x7fffffff;
    return seed / 0x80000000;
  };
  (function () {
    var RealDate = Date;
    var Fixed = function Date() {
      if (!new.target) { throw new TypeError("Date is not available in a post"); }
      var a = Array.prototype.slice.call(arguments);
      return Reflect.construct(RealDate, a.length ? a : [0], new.target === Fixed ? RealDate : new.target);
    };
    Fixed.prototype = RealDate.prototype;
    Fixed.now = function () { return 0; };
    Fixed.UTC = RealDate.UTC;
    Fixed.parse = RealDate.parse;
    global.Date = Fixed;
  })();

  // ---- memory: stop the obvious ways to ask for gigabytes of string -------------------------
  var MAX_STRING = 1 << 20;
  (function () {
    var repeat = String.prototype.repeat, padStart = String.prototype.padStart, padEnd = String.prototype.padEnd;
    String.prototype.repeat = function (n) {
      if (String(this).length * Math.max(0, +n || 0) > MAX_STRING) { throw new RangeError("string too long for a post"); }
      return repeat.call(this, n);
    };
    String.prototype.padStart = function (n, f) {
      if (+n > MAX_STRING) { throw new RangeError("string too long for a post"); }
      return padStart.call(this, n, f);
    };
    String.prototype.padEnd = function (n, f) {
      if (+n > MAX_STRING) { throw new RangeError("string too long for a post"); }
      return padEnd.call(this, n, f);
    };
  })();

  // ---- metering: callbacks run by Boa's native array methods escape the instruction budget, so
  // the common ones are replaced by plain JavaScript, which the VM meters. The callback gets
  // (element, index, array); `thisArg` is not supported. Sparse arrays are walked densely.
  (function () {
    function def(name, fn) {
      Object.defineProperty(Array.prototype, name, { value: fn, writable: true, configurable: true });
    }
    function fun(f) { if (typeof f !== "function") { throw new TypeError(String(f) + " is not a function"); } return f; }
    def("forEach", function (f) { fun(f); for (var i = 0; i < this.length; i++) { if (i in this) { f(this[i], i, this); } } });
    def("map", function (f) { fun(f); var r = new Array(this.length); for (var i = 0; i < this.length; i++) { if (i in this) { r[i] = f(this[i], i, this); } } return r; });
    def("filter", function (f) { fun(f); var r = []; for (var i = 0; i < this.length; i++) { if (i in this && f(this[i], i, this)) { r.push(this[i]); } } return r; });
    def("some", function (f) { fun(f); for (var i = 0; i < this.length; i++) { if (i in this && f(this[i], i, this)) { return true; } } return false; });
    def("every", function (f) { fun(f); for (var i = 0; i < this.length; i++) { if (i in this && !f(this[i], i, this)) { return false; } } return true; });
    def("find", function (f) { fun(f); for (var i = 0; i < this.length; i++) { if (f(this[i], i, this)) { return this[i]; } } return undefined; });
    def("findIndex", function (f) { fun(f); for (var i = 0; i < this.length; i++) { if (f(this[i], i, this)) { return i; } } return -1; });
    def("reduce", function (f, init) {
      fun(f);
      var i = 0, acc = init;
      if (arguments.length < 2) {
        while (i < this.length && !(i in this)) { i++; }
        if (i >= this.length) { throw new TypeError("reduce of empty array with no initial value"); }
        acc = this[i++];
      }
      for (; i < this.length; i++) { if (i in this) { acc = f(acc, this[i], i, this); } }
      return acc;
    });
  })();

  // ---- output ---------------------------------------------------------------------------------
  // Line breaks inside a word or comment would split the block: they become `?`. Anything else
  // that is not printable ASCII is replaced by the host after the run (see run.rs): a regular
  // expression per line costs more than the rest of the post.
  function clean(text) {
    text = String(text);
    if (text.indexOf("\n") >= 0 || text.indexOf("\r") >= 0) {
      text = text.split("\r\n").join("?").split("\n").join("?").split("\r").join("?");
    }
    return text;
  }

  function push(line) {
    if (H.lines.length >= H.cfg.maxLines) { throw new Error("the post wrote more than " + H.cfg.maxLines + " lines"); }
    H.bytes += line.length + 1;
    if (H.bytes > H.cfg.maxBytes) { throw new Error("the post wrote more than " + H.cfg.maxBytes + " bytes"); }
    H.lines.push(line);
  }

  function write(text) {
    text = String(text);
    if (text.indexOf("\n") < 0 && text.indexOf("\r") < 0) { push(text); return; }
    var parts = text.split("\r\n").join("\n").split("\r").join("\n").split("\n");
    for (var i = 0; i < parts.length; i++) { push(parts[i]); }
  }

  function present(w) { return w !== undefined && w !== null && w !== false && String(w) !== ""; }

  function block() {
    var words = [];
    for (var i = 0; i < arguments.length; i++) {
      if (present(arguments[i])) { words.push(String(arguments[i])); }
    }
    if (words.length === 0) { return; }
    var line = words.join(" ");
    if (H.lineNo !== null) {
      line = "N" + H.lineNo + " " + line;
      H.lineNo += H.lineStep;
    }
    push(clean(line));
  }

  function comment(text) {
    var c = H.comment;
    if (!c) { return; }
    var t = clean(text);
    var open = c.open.trim(), close = c.close.trim();
    if (open) { t = t.split(open).join(""); }
    if (close) { t = t.split(close).join(""); }
    t = t.trim();
    if (t.length > 120) { t = t.slice(0, 120).trim(); }
    push(c.open + t + c.close);
  }

  // ---- numbers --------------------------------------------------------------------------------
  function fmt(value, o) {
    if (typeof value !== "number" || !isFinite(value)) { throw new Error("fmt: not a finite number: " + String(value)); }
    if (Math.abs(value) >= 1e15) { throw new Error("fmt: number too large: " + String(value)); }
    o = o || {};
    var d = o.decimals === undefined ? H.decimals : o.decimals;
    if (typeof d !== "number" || d !== Math.floor(d) || d < 0 || d > 9) { throw new Error("fmt: decimals must be 0 to 9"); }
    var s = value.toFixed(d);
    if (!o.trailingZeros && s.indexOf(".") >= 0) {
      var e = s.length;
      while (s.charCodeAt(e - 1) === 48) { e--; }
      if (s.charCodeAt(e - 1) === 46) { e--; }
      s = s.slice(0, e);
    }
    if (s.charCodeAt(0) === 45 && Number(s) === 0) { s = s.slice(1); }
    if (o.forceDecimal && s.indexOf(".") < 0) { s += "."; }
    if (o.forceSign && s.charAt(0) !== "-") { s = "+" + s; }
    return s;
  }

  function modal(prefix, o) {
    if (H.modals.length >= 1000) { throw new Error("a post may make at most 1000 modal values"); }
    var last = null;
    prefix = String(prefix);
    function text(v) { return typeof v === "string" ? v : fmt(v, o); }
    var m = {
      format: function (v) {
        var s = text(v);
        if (s === last) { return ""; }
        last = s;
        return prefix + s;
      },
      force: function (v) {
        last = text(v);
        return prefix + last;
      },
      reset: function () { last = null; },
    };
    H.modals.push(m);
    return m;
  }

  // ---- properties -----------------------------------------------------------------------------
  // The script's `post`. Looked up by an indirect eval because Boa resolves a global `const`
  // declared after this function was compiled as undefined.
  function getPost() {
    if (!H.post) { H.post = (0, eval)('typeof post === "object" ? post : null'); }
    return H.post;
  }

  function defaults() {
    var p = getPost();
    return p && p.properties && typeof p.properties === "object" ? p.properties : {};
  }

  function property(name) {
    var d = defaults();
    if (Object.prototype.hasOwnProperty.call(H.cfg.props, name)) { return H.cfg.props[name]; }
    if (Object.prototype.hasOwnProperty.call(d, name)) { return d[name]; }
    throw new Error("unknown post property `" + name + "`");
  }

  function error(msg) { throw new Error(String(msg)); }

  global.write = write;
  global.block = block;
  global.comment = comment;
  global.fmt = fmt;
  global.modal = modal;
  global.property = property;
  global.error = error;

  // ---- driver ---------------------------------------------------------------------------------
  function meta() {
    H.post = null;
    var post = getPost();
    if (!post) { throw new Error("the script defines no `post` object"); }
    var props = post.properties;
    if (props !== undefined && props !== null) {
      Object.keys(props).forEach(function (k) {
        var t = typeof props[k];
        if (t !== "string" && t !== "number" && t !== "boolean") { throw new Error("property `" + k + "` must be text, a number or true/false"); }
      });
    }
    var events = {};
    EVENTS.forEach(function (n) { events[n] = typeof global[n] === "function"; });
    return JSON.stringify({
      name: post.name, description: post.description, extension: post.extension, units: post.units,
      lineNumbers: post.lineNumbers === undefined ? null : post.lineNumbers,
      comment: post.comment === undefined ? null : post.comment,
      decimals: post.decimals === undefined ? 3 : post.decimals,
      properties: post.properties === undefined ? {} : post.properties,
      lathe: post.lathe === undefined ? null : post.lathe,
      technologies: post.technologies === undefined ? null : post.technologies,
      feedDecimals: post.feedDecimals === undefined ? null : post.feedDecimals,
      angleWords: post.angleWords === undefined ? null : post.angleWords,
      readBack: post.readBack === undefined ? null : post.readBack,
      events: events,
    });
  }

  function call(name, a, b, c) {
    var f = H.ev[name];
    if (!f) { return false; }
    f(a, b, c);
    return true;
  }

  function need(name, what) {
    if (!H.ev[name]) { throw new Error("the post defines no " + name + ", needed to write " + what); }
  }

  function begin(cfgJson, programJson) {
    H.cfg = JSON.parse(cfgJson);
    H.post = null;
    var post = getPost();
    if (!post) { throw new Error("the script defines no `post` object"); }
    var defs = defaults();
    Object.keys(H.cfg.props).forEach(function (k) {
      if (!Object.prototype.hasOwnProperty.call(defs, k)) { throw new Error("unknown post property `" + k + "`"); }
      if (typeof defs[k] !== typeof H.cfg.props[k]) { throw new Error("post property `" + k + "` must be a " + typeof defs[k]); }
    });
    H.lines = []; H.bytes = 0;
    H.tool = null; H.rpm = null; H.coolant = "off"; H.lastOp = null; H.css = null;
    // What the post writes: its `technologies`, else turning only for `lathe: true`, else milling only.
    var techs = post.technologies;
    H.turns = techs ? techs.indexOf("turning") >= 0 : post.lathe === true;
    H.mills = techs ? techs.indexOf("milling") >= 0 : post.lathe !== true;
    H.group = null;
    H.marks = [];
    H.drivenRpm = null;
    var ln = post.lineNumbers;
    H.lineNo = ln ? ln.start : null;
    H.lineStep = ln ? ln.step : 1;
    H.comment = post.comment || null;
    H.decimals = post.decimals === undefined ? 3 : post.decimals;
    H.ev = {};
    EVENTS.forEach(function (n) { H.ev[n] = typeof global[n] === "function" ? global[n] : null; });
    H.modals.forEach(function (m) { m.reset(); });
    H.program = JSON.parse(programJson);
    call("onProgramStart", H.program);
  }

  function operation(opJson) {
    var op = JSON.parse(opJson);
    var moves = op.moves;
    var cycles = op.cycles || [];
    delete op.moves;
    delete op.cycles;
    H.lastOp = op;
    var firstLine = H.lines.length;
    var turning = !!op.lathe;
    if (turning && !H.turns) {
      throw new Error("operation `" + op.name + "` is a turning operation: this post writes milling programs (use a lathe post)");
    }
    if (!turning && !H.mills) {
      throw new Error("operation `" + op.name + "` is not a turning operation: this post writes lathe programs only");
    }
    if (H.mills && H.turns) {
      // A post that writes both technologies is told where one ends and the other begins: the host lets the cooling stop first, the post
      // leaves the old mode (clear of the work, old spindle off, the control's mode), and the tool, speed, cooling and tilt that follow are
      // those of the new technology. Every state the post remembers is forgotten. The first operation is announced too (`from` is null).
      var group = turning ? "turning" : "milling";
      if (H.group !== group) {
        if (H.group !== null) { need("onTechnology", "a change from " + H.group + " to " + group); }
        if (H.coolant !== "off") { call("onCoolant", false, op, H.coolant); H.coolant = "off"; }
        call("onTechnology", { from: H.group, to: group, technology: op.technology }, op);
        H.group = group;
        H.tool = null; H.rpm = null; H.css = null; H.driven = null; H.drivenRpm = null;
      }
    }
    H.modals.forEach(function (m) { m.reset(); });
    call("onOperationStart", op);
    if (H.tool !== op.tool.number) {
      if (H.coolant !== "off") { call("onCoolant", false, op, H.coolant); H.coolant = "off"; }
      call("onToolChange", op.tool, op);
      H.tool = op.tool.number;
      H.rpm = null;
      H.css = null;
    }
    if (op.measure) {
      // A measuring operation (a touch probe): no spindle speed and no coolant. The post writes the measuring cycle of its control from the
      // machine-neutral task `op.measure`; `moves` is the path the probe travels, for a post that writes single blocks instead. The spindle
      // state is unknown afterwards, so the next operation sets it again.
      need("onMeasure", "a measuring operation (touch probe)");
      H.rpm = null;
      H.css = null;
      H.driven = null;
      H.ev.onMeasure(op.measure, op, moves);
      call("onOperationEnd", op);
      H.marks.push([firstLine, H.lines.length]);
      return;
    }
    var driven = op.lathe && op.lathe.driven ? op.lathe.driven : null;
    H.driven = driven;
    if (driven) {
      // A driven (live) tool: the main spindle stops and the tool's own spindle runs; the post writes both in these two events.
      need("onDrivenStart", "a driven (live) tool");
      need("onDrivenEnd", "a driven (live) tool");
      H.rpm = null;
      H.css = null;
      H.drivenRpm = op.spindleRpm;
      if (H.coolant !== op.coolantMode) {
        if (H.coolant !== "off") { call("onCoolant", false, op, H.coolant); }
        if (op.coolantMode !== "off") { call("onCoolant", true, op, op.coolantMode); }
        H.coolant = op.coolantMode;
      }
      H.ev.onDrivenStart(driven, op);
    } else if (op.lathe && op.lathe.css !== undefined) {
      // Constant surface speed: the speed and its limit are the state, not the rpm.
      var key = op.lathe.speed + "/" + op.lathe.rpmLimit;
      if (H.css !== key) {
        need("onSpindleCss", "constant surface speed");
        H.ev.onSpindleCss({ speed: op.lathe.speed, speedMetric: op.lathe.css, limit: op.lathe.rpmLimit }, op);
        H.css = key;
        H.rpm = null;
      }
    } else if (H.rpm !== op.spindleRpm) {
      call("onSpindle", op.spindleRpm, op);
      H.rpm = op.spindleRpm;
      H.css = null;
    }
    if (!driven && H.coolant !== op.coolantMode) {
      if (H.coolant !== "off") { call("onCoolant", false, op, H.coolant); }
      if (op.coolantMode !== "off") { call("onCoolant", true, op, op.coolantMode); }
      H.coolant = op.coolantMode;
    }
    if (op.tilt && op.tilt.changes.length) {
      // A tilted work plane (3+2): the rotary axes turn before the operation's moves, and back to 0 after one.
      need("onOrientation", "a tilted work plane (3+2): the post has to set the rotary axes");
      H.ev.onOrientation(op.tilt, op);
    }
    var from = null;
    var nextCycle = 0;
    var handledEnd = -1;
    // A tap written as single blocks: the move that feeds back out, where the spindle turns round.
    var tapOut = -1;
    for (var k = 0; k < moves.length; k++) {
      var cyc = nextCycle < cycles.length ? cycles[nextCycle] : null;
      if (cyc && cyc.first === k) {
        nextCycle++;
        if (driven && !cyc.expanded) { throw new Error("operation `" + op.name + "`: a driven tool is written as single moves, not as a cycle"); }
        if (cyc.expanded) {
          // Single blocks: the post never sees a cycle, only its moves (a tap also its reversal).
          tapOut = -1;
          if (cyc.type === "tap") {
            for (var q = k + cyc.count - 1; q >= k; q--) {
              if (moves[q][0] === 1) { tapOut = q; break; }
            }
          }
        } else if (H.ev.onCycle) {
          cyc.repeat = cyc.repeat && handledEnd === k;
          cyc.from = from;
          var handled = H.ev.onCycle(cyc);
          if (handled !== false) {
            var lastMove = moves[k + cyc.count - 1];
            if (lastMove && lastMove.length > 3 && lastMove[0] !== 3) { from = { x: lastMove[1], y: lastMove[2], z: lastMove[3] }; }
            else { from = { x: cyc.x, y: cyc.y, z: cyc.endZ }; }
            handledEnd = k + cyc.count;
            k += cyc.count - 1;
            continue;
          }
        }
      }
      var m = moves[k];
      var t = m[0];
      if (t === 3) {
        need("onDwell", "a dwell");
        H.ev.onDwell(m[1]);
        continue;
      }
      if (t === 4) {
        if (driven) { throw new Error("operation `" + op.name + "`: a driven tool takes no cutter compensation in the control: let SolidCraft compensate"); }
        need("onCompensation", "cutter radius compensation: let SolidCraft compensate in this operation, or use a post that supports it");
        H.ev.onCompensation({ mode: ["off", "left", "right"][m[1]], d: m[2], from: from });
        continue;
      }
      if (t === 5) {
        if (driven) {
          // A driven tool has a spindle of its own: its speed is the post's `onDrivenSpeed`, never `onSpindle`, which starts the main spindle.
          if (H.drivenRpm !== m[1]) {
            if (!H.ev.onDrivenSpeed) {
              throw new Error("operation `" + op.name + "` changes the speed of the driven tool and the post defines no onDrivenSpeed (onSpindle would start the main spindle)");
            }
            H.ev.onDrivenSpeed(m[1], op);
            H.drivenRpm = m[1];
          }
          continue;
        }
        // The spindle changes speed inside the operation (slower while going down into the material).
        if (H.rpm !== m[1]) {
          need("onSpindle", "a spindle speed");
          H.ev.onSpindle(m[1], H.lastOp);
          H.rpm = m[1];
          H.css = null;
        }
        continue;
      }
      var mv = { x: m[1], y: m[2], z: m[3], from: from };
      if (driven) { mv.mode = driven.mode; }
      if (k === tapOut) {
        need("onSpindleReverse", "tapping as single blocks (the spindle turns round at the bottom)");
        H.ev.onSpindleReverse(true, H.lastOp);
      }
      if (t === 0) {
        mv.type = "rapid"; mv.feed = null;
        need("onRapid", "a rapid move");
        H.ev.onRapid(mv);
      } else if (t === 1) {
        mv.type = "linear"; mv.feed = m[4];
        need("onLinear", "a cutting move");
        H.ev.onLinear(mv);
      } else if (t === 6) {
        // A turning arc in the X-Z plane: x is the radius, i and k the centre from the start (i a radius).
        mv.type = "turnArc"; mv.feed = m[4]; mv.cx = m[5]; mv.cz = m[6]; mv.ccw = m[7] === 1;
        mv.i = m[8]; mv.k = m[9]; mv.sweep = m[10]; mv.plane = "ZX";
        need("onTurnArc", "a turning arc");
        H.ev.onTurnArc(mv);
      } else if (t === 7) {
        mv.type = "thread"; mv.lead = m[4]; mv.feed = m[4];
        need("onThread", "a thread");
        H.ev.onThread(mv);
      } else {
        mv.type = "arc"; mv.feed = m[4]; mv.cx = m[5]; mv.cy = m[6]; mv.ccw = m[7] === 1;
        mv.i = m[8]; mv.j = m[9]; mv.sweep = m[10]; mv.plane = "XY";
        if (m[11] === 1) { mv.leadArc = "in"; } else if (m[11] === 2) { mv.leadArc = "out"; }
        need("onArc", "an arc");
        H.ev.onArc(mv);
      }
      from = { x: mv.x, y: mv.y, z: mv.z };
      if (k === tapOut) { H.ev.onSpindleReverse(false, H.lastOp); }
    }
    if (driven) { H.ev.onDrivenEnd(driven, op); H.driven = null; }
    call("onOperationEnd", op);
    // The lines this operation wrote: from the first to one past the last (0-based, as the text's lines are counted).
    H.marks.push([firstLine, H.lines.length]);
  }

  function end() {
    if (H.coolant !== "off") { call("onCoolant", false, H.lastOp, H.coolant); H.coolant = "off"; }
    call("onProgramEnd", H.program);
    return H.lines.length ? H.lines.join("\n") + "\n" : "";
  }

  // `onLinear` etc. are called through the table so a post can also be a plain object of
  // functions; the driver itself is reachable only through this one name.
  Object.defineProperty(global, "__host", { value: { meta: meta, begin: begin, operation: operation, end: end, marks: function () { return JSON.stringify(H.marks); } } });
})(globalThis);
