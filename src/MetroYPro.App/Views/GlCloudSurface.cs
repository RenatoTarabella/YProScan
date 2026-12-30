using System.Runtime.InteropServices;
using Avalonia;
using Avalonia.Controls;
using Avalonia.OpenGL;
using Avalonia.OpenGL.Controls;

namespace MetroYPro.App.Views;

/// <summary>
/// Nuvola e mesh disegnate dalla scheda video (OpenGL): i dati vanno nella sua memoria una volta sola e la rotazione
/// costa solo una matrice. Stessa luce, stessi colori e stessa prospettiva del disegno software di PointCloudView,
/// che resta per il lazo, le misure e i computer senza OpenGL. Le funzioni GL si caricano dal driver.
/// </summary>
sealed unsafe class GlCloudSurface(PointCloudView owner) : OpenGlControlBase
{
    const int GL_COLOR_BUFFER_BIT = 0x4000, GL_DEPTH_BUFFER_BIT = 0x100, GL_DEPTH_TEST = 0x0B71, GL_LEQUAL = 0x0203;
    const int GL_ARRAY_BUFFER = 0x8892, GL_ELEMENT_ARRAY_BUFFER = 0x8893, GL_STATIC_DRAW = 0x88E4, GL_DYNAMIC_DRAW = 0x88E8;
    const int GL_FLOAT = 0x1406, GL_UNSIGNED_BYTE = 0x1401, GL_UNSIGNED_INT = 0x1405, GL_POINTS = 0, GL_TRIANGLES = 4;
    const int GL_VERTEX_SHADER = 0x8B31, GL_FRAGMENT_SHADER = 0x8B30, GL_COMPILE_STATUS = 0x8B81, GL_LINK_STATUS = 0x8B82;
    const int GL_PROGRAM_POINT_SIZE = 0x8642, GL_CULL_FACE = 0x0B44, GL_SCISSOR_TEST = 0x0C11, GL_BLEND = 0x0BE2;
    const int GL_FRAMEBUFFER = 0x8D40, GL_VENDOR = 0x1F00, GL_RENDERER = 0x1F01, GL_VERSION = 0x1F02;

    // funzioni del driver
    delegate* unmanaged<int, int, int, int, void> _viewport;
    delegate* unmanaged<float, float, float, float, void> _clearColor;
    delegate* unmanaged<int, void> _clear, _enable, _disable, _depthFunc, _useProgram, _enableAttrib, _disableAttrib,
        _compileShader, _linkProgram, _deleteShader, _deleteProgram, _bindVertexArray;
    delegate* unmanaged<int, float, void> _attrib1f;
    delegate* unmanaged<int, float, float, float, void> _attrib3f;
    delegate* unmanaged<int, int*, void> _genBuffers, _deleteBuffers, _genVertexArrays, _deleteVertexArrays;
    delegate* unmanaged<int, int, void> _bindBuffer, _attachShader, _bindFramebuffer;
    delegate* unmanaged<int, nint, void*, int, void> _bufferData;
    delegate* unmanaged<int, nint, nint, void*, void> _bufferSubData;
    delegate* unmanaged<int, int> _createShader;
    delegate* unmanaged<int> _createProgram;
    delegate* unmanaged<int, int, byte**, int*, void> _shaderSource;
    delegate* unmanaged<int, int, int*, void> _getShaderiv, _getProgramiv;
    delegate* unmanaged<int, int, int*, byte*, void> _getShaderInfoLog, _getProgramInfoLog;
    delegate* unmanaged<int, int, byte*, void> _bindAttribLocation;
    delegate* unmanaged<int, byte*, int> _getUniformLocation;
    delegate* unmanaged<int, int, byte, float*, void> _uniformMatrix4fv, _uniformMatrix3fv;
    delegate* unmanaged<int, float, void> _uniform1f;
    delegate* unmanaged<int, float, float, void> _uniform2f;
    delegate* unmanaged<int, int, int, byte, int, nint, void> _attribPointer;
    delegate* unmanaged<int, int, int, void> _drawArrays;
    delegate* unmanaged<int, int, int, nint, void> _drawElements;
    delegate* unmanaged<int, byte*> _getString;

    bool _ok;
    int _vao;
    int _pointProg, _meshProg;
    int _pPos, _pNrm, _pSel, _mPos, _mNrm, _mIdx;
    int _pointCount, _meshIndexCount;
    int _lPos, _lNrm, _liveCount, _liveVer = -1;       // anteprima dal vivo (punti aggiunti dopo l'ultima nuvola)
    int _liveCap, _liveSent, _liveResets = -1;         // punti: posto sulla scheda video, gia' mandati; ripartenze viste
    bool _pointHasN;
    int _pointsVer = -1, _selVer = -1, _meshVer = -1, _sizesVer = -1;
    int _pSize;
    int _lLev;                                          // livello di copertura dei punti dal vivo (un byte a punto)
    bool _pointHasSize;

    const int APos = 0, ANrm = 1, ASel = 2, ASize = 3, ACov = 4;

    public void Request() => RequestNextFrameRendering();

    protected override void OnOpenGlInit(GlInterface gl)
    {
        try
        {
            Load(gl);
            _uniforms.Clear();
            var v = GlVersion;
            bool es = v.Type == GlProfileType.OpenGLES;
            string? err = null;
            // desktop: prima GLSL 1.20 (contesti compatibili), poi 1.50 (contesti "core"); ES: GLSL 1.00
            foreach (var hdr in es ? new[] { Header.Es } : new[] { Header.Legacy, Header.Core })
            {
                _pointProg = Program(hdr, PointVs, PointFs, out err);
                _meshProg = _pointProg == 0 ? 0 : Program(hdr, MeshVs, MeshFs, out err);
                if (_meshProg != 0)
                {
                    if (hdr == Header.Core || _genVertexArrays != null)
                        TryVao();
                    break;
                }
                if (_pointProg != 0)
                    _deleteProgram(_pointProg);
                _pointProg = 0;
            }
            if (_meshProg == 0)
                throw new InvalidOperationException("shaders: " + err);
            int* b = stackalloc int[10];
            _genBuffers(10, b);
            (_pPos, _pNrm, _pSel, _mPos, _mNrm, _mIdx) = (b[0], b[1], b[2], b[3], b[4], b[5]);
            (_lPos, _lNrm, _pSize, _lLev) = (b[6], b[7], b[8], b[9]);
            _ok = true;
            owner.GlReady = true;
            owner.ReportRenderer($"3D view: OpenGL {Str(GL_VERSION)} ({Str(GL_RENDERER)})");
        }
        catch (Exception ex)
        {
            _ok = false;
            owner.GlReady = false;
            owner.ReportRenderer("3D view: OpenGL not available, drawing in software (" + ex.Message + ")");
        }
        _pointsVer = _selVer = _meshVer = _liveVer = _sizesVer = -1;
        _liveCap = _liveSent = 0;
    }

    protected override void OnOpenGlDeinit(GlInterface gl)
    {
        if (!_ok)
            return;
        int* b = stackalloc int[10] { _pPos, _pNrm, _pSel, _mPos, _mNrm, _mIdx, _lPos, _lNrm, _pSize, _lLev };
        _deleteBuffers(10, b);
        if (_vao != 0)
        {
            int vao = _vao;
            _deleteVertexArrays(1, &vao);
        }
        _deleteProgram(_pointProg);
        _deleteProgram(_meshProg);
        _ok = false;
        owner.GlReady = false;
    }

    protected override void OnOpenGlLost()
    {
        _ok = false;
        owner.GlReady = false;
        base.OnOpenGlLost();
    }

    protected override void OnOpenGlRender(GlInterface gl, int fb)
    {
        if (!_ok)
            return;
        double scale = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        int w = Math.Max(1, (int)(Bounds.Width * scale)), h = Math.Max(1, (int)(Bounds.Height * scale));
        _bindFramebuffer(GL_FRAMEBUFFER, fb);
        _viewport(0, 0, w, h);
        _disable(GL_SCISSOR_TEST);
        _disable(GL_BLEND);
        _disable(GL_CULL_FACE);
        _clearColor(11 / 255f, 12 / 255f, 15 / 255f, 1);
        _clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        if (_vao != 0)
            _bindVertexArray(_vao);
        Upload();
        if (owner.GlView(w, h) is not { } view)
            return;
        _enable(GL_DEPTH_TEST);
        _depthFunc(GL_LEQUAL);

        // prospettiva del disegno software: u = w/2 + f x / zc + panX (y verso il basso), zc = z + dist
        double near = Math.Max(1, view.Dist - 8 * view.Radius), far = view.Dist + 8 * view.Radius;
        double a = (far + near) / (far - near), bz = -2 * far * near / (far - near);
        double sx = 2 * view.F / w, sy = -2 * view.F / h, ox = 2 * view.PanX / w, oy = -2 * view.PanY / h;
        // per colonne: clip = P (v + (0,0,dist)), v = M (p - c)
        float* mvp = stackalloc float[16]
        {
            (float)sx, 0, 0, 0,
            0, (float)sy, 0, 0,
            (float)ox, (float)oy, (float)a, 1,
            (float)(ox * view.Dist), (float)(oy * view.Dist), (float)(a * view.Dist + bz), (float)view.Dist,
        };
        var M = view.M;
        float* rot = stackalloc float[9]
        {
            (float)M[0], (float)M[3], (float)M[6],
            (float)M[1], (float)M[4], (float)M[7],
            (float)M[2], (float)M[5], (float)M[8],
        };
        bool mesh = owner.GlMesh is not null && _meshIndexCount > 0;
        int prog = mesh ? _meshProg : _pointProg;
        _useProgram(prog);
        _uniformMatrix4fv(Uniform(prog, "uMvp"), 1, 0, mvp);
        _uniformMatrix3fv(Uniform(prog, "uRot"), 1, 0, rot);
        Set3(prog, "uCenter", view.Cx, view.Cy, view.Cz);
        _uniform1f(Uniform(prog, "uDist"), (float)view.Dist);
        if (mesh)
        {
            Bind(_mPos, APos, 3, GL_FLOAT, false);
            Bind(_mNrm, ANrm, 3, GL_FLOAT, false);
            _bindBuffer(GL_ELEMENT_ARRAY_BUFFER, _mIdx);
            _drawElements(GL_TRIANGLES, _meshIndexCount, GL_UNSIGNED_INT, 0);
            _bindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        }
        else if (_pointCount > 0 || _liveCount > 0)
        {
            if (GlVersion.Type != GlProfileType.OpenGLES)
                _enable(GL_PROGRAM_POINT_SIZE);
            _uniform1f(Uniform(prog, "uF"), (float)view.F);
            _uniform1f(Uniform(prog, "uHasN"), _pointHasN ? 1 : 0);
            _uniform1f(Uniform(prog, "uCov"), 0);
            _disableAttrib(ACov);
            _attrib1f(ACov, 0);
            _uniform2f(Uniform(prog, "uDepth"), (float)(view.Dist - view.Radius), (float)(view.Dist + view.Radius));
            Bind(_pPos, APos, 3, GL_FLOAT, false);
            if (_pointHasN)
                Bind(_pNrm, ANrm, 3, GL_FLOAT, false);
            else
            {
                _disableAttrib(ANrm);
                _attrib3f(ANrm, 0, 0, 0);
            }
            if (_pointCount > 0)
            {
                Bind(_pSel, ASel, 1, GL_UNSIGNED_BYTE, true);
                if (_pointHasSize)
                    Bind(_pSize, ASize, 1, GL_FLOAT, false);
                else
                {
                    _disableAttrib(ASize);
                    _attrib1f(ASize, PointCloudView.DefaultPointSize);
                }
                _drawArrays(GL_POINTS, 0, _pointCount);
            }
            if (_liveCount > 0)
            {
                _uniform1f(Uniform(prog, "uHasN"), 1);
                Bind(_lPos, APos, 3, GL_FLOAT, false);
                Bind(_lNrm, ANrm, 3, GL_FLOAT, false);
                _disableAttrib(ASel);
                _attrib1f(ASel, 0);
                _disableAttrib(ASize);
                _attrib1f(ASize, PointCloudView.DefaultPointSize);
                if (owner.CoverageColors)
                {
                    _uniform1f(Uniform(prog, "uCov"), 1);
                    Bind(_lLev, ACov, 1, GL_UNSIGNED_BYTE, false);
                }
                _drawArrays(GL_POINTS, 0, _liveCount);
            }
        }
        _disableAttrib(APos);
        _disableAttrib(ANrm);
        _disableAttrib(ASel);
        _disableAttrib(ASize);
        _disableAttrib(ACov);
        _bindBuffer(GL_ARRAY_BUFFER, 0);
        _useProgram(0);
        _disable(GL_DEPTH_TEST);
        if (_vao != 0)
            _bindVertexArray(0);
    }

    /// <summary>Manda alla scheda video solo quello che e' cambiato.</summary>
    void Upload()
    {
        if (owner.LiveVersion != _liveVer)
        {
            _liveVer = owner.LiveVersion;
            _liveCount = owner.GlLiveCount;
            // Solo la coda nuova: a scansione in corso i punti dal vivo sono tutta la vista (milioni), e rimandarli
            // tutti 20 volte al secondo costava quanto la nuvola intera. Il posto si prende a raddoppi.
            if (owner.LiveResets != _liveResets)
            {
                _liveResets = owner.LiveResets;
                _liveSent = 0;
            }
            if (_liveCount > _liveCap)
            {
                _liveCap = Math.Max(Math.Max(2 * _liveCap, _liveCount), 1 << 16);
                foreach (int b in new[] { _lPos, _lNrm })
                {
                    _bindBuffer(GL_ARRAY_BUFFER, b);
                    _bufferData(GL_ARRAY_BUFFER, (nint)_liveCap * 12, null, GL_DYNAMIC_DRAW);
                }
                _bindBuffer(GL_ARRAY_BUFFER, _lLev);
                _bufferData(GL_ARRAY_BUFFER, _liveCap, null, GL_DYNAMIC_DRAW);
                _liveSent = 0;
            }
            // livelli di copertura: il tratto cambiato tra i punti gia' mandati, poi la coda nuova
            var (lo, hi) = owner.TakeLevelsDirty();
            hi = Math.Min(hi, _liveSent);
            if (hi > lo)
                Levels(lo, hi - lo);
            if (_liveCount > _liveSent)
            {
                Tail(_lPos, owner.GlLivePoints, 3 * _liveSent, 3 * (_liveCount - _liveSent));
                Tail(_lNrm, owner.GlLiveNormals, 3 * _liveSent, 3 * (_liveCount - _liveSent));
                Levels(_liveSent, _liveCount - _liveSent);
            }
            _liveSent = _liveCount;
        }
        if (owner.PointsVersion != _pointsVer)
        {
            _pointsVer = owner.PointsVersion;
            var p = owner.GlPoints;
            var n = owner.GlNormals;
            _pointCount = p.Length / 3;
            Data(_pPos, p);
            _pointHasN = n.Length == p.Length && n.Length > 0;
            if (_pointHasN)
                Data(_pNrm, n);
            _selVer = -1;
        }
        if (owner.SizesVersion != _sizesVer)
        {
            _sizesVer = owner.SizesVersion;
            var s = owner.GlSizes;
            _pointHasSize = s.Length == _pointCount && s.Length > 0;
            if (_pointHasSize)
                Data(_pSize, s);
        }
        if (owner.SelectionVersion != _selVer)
        {
            _selVer = owner.SelectionVersion;
            var sel = owner.GlSelection;
            var bytes = new byte[_pointCount];
            // 255 = selezionato (rosso), 128 = seconda scansione dell'unione a mano (azzurro)
            int second = owner.GlSecondFrom;
            if (second >= 0)
                for (int i = second; i < bytes.Length; i++)
                    bytes[i] = 128;
            for (int i = 0; i < Math.Min(sel.Length, bytes.Length); i++)
                if (sel[i])
                    bytes[i] = 255;
            fixed (byte* q = bytes)
            {
                _bindBuffer(GL_ARRAY_BUFFER, _pSel);
                _bufferData(GL_ARRAY_BUFFER, bytes.Length, q, GL_STATIC_DRAW);
            }
        }
        if (owner.MeshVersion != _meshVer)
        {
            _meshVer = owner.MeshVersion;
            if (owner.GlMesh is { } m)
            {
                Data(_mPos, m.Vertices);
                var nrm = owner.GlMeshNormals;
                Data(_mNrm, nrm.Length == m.Vertices.Length ? nrm : new float[m.Vertices.Length]);
                fixed (int* q = m.Triangles)
                {
                    _bindBuffer(GL_ELEMENT_ARRAY_BUFFER, _mIdx);
                    _bufferData(GL_ELEMENT_ARRAY_BUFFER, (nint)m.Triangles.Length * 4, q, GL_STATIC_DRAW);
                    _bindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
                }
                _meshIndexCount = m.Triangles.Length;
            }
            else
                _meshIndexCount = 0;
        }
        _bindBuffer(GL_ARRAY_BUFFER, 0);
    }

    void Data(int buffer, float[] a, int count = -1)
    {
        fixed (float* q = a)
        {
            _bindBuffer(GL_ARRAY_BUFFER, buffer);
            _bufferData(GL_ARRAY_BUFFER, (nint)(count < 0 ? a.Length : count) * 4, q, GL_STATIC_DRAW);
        }
    }

    /// <summary>count float da a[from] nello stesso posto del buffer (gia' grande abbastanza).</summary>
    void Tail(int buffer, float[] a, int from, int count)
    {
        fixed (float* q = a)
        {
            _bindBuffer(GL_ARRAY_BUFFER, buffer);
            _bufferSubData(GL_ARRAY_BUFFER, (nint)from * 4, (nint)count * 4, q + from);
        }
    }

    /// <summary>count livelli di copertura da from nello stesso posto del buffer.</summary>
    void Levels(int from, int count)
    {
        fixed (byte* q = owner.GlLiveLevels)
        {
            _bindBuffer(GL_ARRAY_BUFFER, _lLev);
            _bufferSubData(GL_ARRAY_BUFFER, from, count, q + from);
        }
    }

    void Bind(int buffer, int attrib, int size, int type, bool normalized)
    {
        _bindBuffer(GL_ARRAY_BUFFER, buffer);
        _attribPointer(attrib, size, type, normalized ? (byte)1 : (byte)0, 0, 0);
        _enableAttrib(attrib);
    }

    readonly Dictionary<(int, string), int> _uniforms = [];

    int Uniform(int prog, string name)
    {
        if (_uniforms.TryGetValue((prog, name), out int loc))
            return loc;
        var bytes = System.Text.Encoding.ASCII.GetBytes(name + "\0");
        fixed (byte* q = bytes)
            loc = _getUniformLocation(prog, q);
        return _uniforms[(prog, name)] = loc;
    }

    delegate* unmanaged<int, float, float, float, void> _uniform3f;

    void Set3(int prog, string name, double x, double y, double z) =>
        _uniform3f(Uniform(prog, name), (float)x, (float)y, (float)z);

    string Str(int name)
    {
        var p = _getString(name);
        return p == null ? "?" : Marshal.PtrToStringAnsi((nint)p) ?? "?";
    }

    void TryVao()
    {
        if (_genVertexArrays == null || _bindVertexArray == null)
            return;
        int vao;
        _genVertexArrays(1, &vao);
        _vao = vao;
    }

    // ---------- shader ----------

    enum Header { Legacy, Core, Es }

    static string Prefix(Header h, bool fragment) => h switch
    {
        Header.Legacy => "#version 120\n",
        Header.Es => "#version 100\nprecision highp float;\n",
        _ => fragment
            ? "#version 150\n#define varying in\nout vec4 fragColor_;\n#define gl_FragColor fragColor_\n"
            : "#version 150\n#define attribute in\n#define varying out\n",
    };

    // luce da sopra a sinistra verso la scena, piu' riempimento verso chi guarda (come il disegno software)
    const string PointVs = """
        attribute vec3 aPos; attribute vec3 aNrm; attribute float aSel; attribute float aSize; attribute float aCov;
        uniform mat4 uMvp; uniform mat3 uRot; uniform vec3 uCenter; uniform float uDist; uniform float uF;
        uniform float uHasN; uniform vec2 uDepth; uniform float uCov;
        varying vec3 vCol;
        void main() {
            vec3 v = uRot * (aPos - uCenter);
            float zc = v.z + uDist;
            gl_Position = uMvp * vec4(v, 1.0);
            // aSize: diameter of the point (mm), from the density of the cloud around it after the scan
            gl_PointSize = clamp(ceil(aSize * uF / max(zc, 1.0)), 1.0, 6.0);
            float li = 0.75;
            if (uHasN > 0.5) {
                vec3 n = uRot * aNrm;
                if (n.z > 0.0) n = -n;
                li = 0.12 + 0.78 * max(0.0, -dot(n, vec3(-0.40, -0.55, 0.73))) + max(0.0, -n.z) * 0.25;
            }
            float t = clamp((zc - uDepth.x) / (uDepth.y - uDepth.x), 0.0, 1.0);
            vec3 c = li * vec3(238.0 - 45.0 * t, 226.0 - 30.0 * t, 205.0 + 20.0 * t) / 255.0;
            if (aSel > 0.75) c = vec3(li + 40.0 / 255.0, c.g * 0.35, c.b * 0.3);
            else if (aSel > 0.25) c = li * vec3(110.0, 185.0, 255.0) / 255.0;
            // Coverage (live points): how many times the cell has been seen, from dark to bright. The four colours
            // differ by lightness first (luminance 53, 95, 151, 222 of 255), so they read without telling hues apart;
            // the light only shades them a little (0.8 to 1), never enough to make one level look like another.
            if (uCov > 0.5) {
                vec3 k = aCov < 0.5 ? vec3(72.0, 40.0, 120.0) : aCov < 1.5 ? vec3(49.0, 104.0, 142.0)
                       : aCov < 2.5 ? vec3(53.0, 183.0, 121.0) : vec3(253.0, 231.0, 37.0);
                c = (0.8 + 0.2 * clamp(li, 0.0, 1.0)) * k / 255.0;
            }
            vCol = clamp(c, 0.0, 1.0);
        }
        """;

    const string PointFs = """
        varying vec3 vCol;
        void main() { gl_FragColor = vec4(vCol, 1.0); }
        """;

    const string MeshVs = """
        attribute vec3 aPos; attribute vec3 aNrm;
        uniform mat4 uMvp; uniform mat3 uRot; uniform vec3 uCenter; uniform float uDist;
        varying float vLit;
        void main() {
            vec3 v = uRot * (aPos - uCenter);
            gl_Position = uMvp * vec4(v, 1.0);
            vec3 n = uRot * aNrm;
            if (dot(n, v + vec3(0.0, 0.0, uDist)) > 0.0) n = -n;
            vLit = 0.12 + 0.78 * max(0.0, -dot(n, vec3(-0.40, -0.55, 0.73))) + 0.2 * max(0.0, -n.z);
        }
        """;

    // il retro dei triangoli piu' scuro
    const string MeshFs = """
        varying float vLit;
        void main() {
            float l = gl_FrontFacing ? vLit : vLit * 0.45;
            gl_FragColor = vec4(clamp(l * vec3(236.0, 226.0, 208.0) / 255.0, 0.0, 1.0), 1.0);
        }
        """;

    int Program(Header h, string vs, string fs, out string? error)
    {
        error = null;
        int v = Shader(GL_VERTEX_SHADER, Prefix(h, false) + vs, ref error);
        int f = v == 0 ? 0 : Shader(GL_FRAGMENT_SHADER, Prefix(h, true) + fs, ref error);
        if (f == 0)
        {
            if (v != 0)
                _deleteShader(v);
            return 0;
        }
        int p = _createProgram();
        _attachShader(p, v);
        _attachShader(p, f);
        BindAttrib(p, APos, "aPos");
        BindAttrib(p, ANrm, "aNrm");
        BindAttrib(p, ASel, "aSel");
        BindAttrib(p, ASize, "aSize");
        BindAttrib(p, ACov, "aCov");
        _linkProgram(p);
        _deleteShader(v);
        _deleteShader(f);
        int ok;
        _getProgramiv(p, GL_LINK_STATUS, &ok);
        if (ok == 0)
        {
            byte* log = stackalloc byte[1024];
            int len;
            _getProgramInfoLog(p, 1024, &len, log);
            error = Marshal.PtrToStringAnsi((nint)log, Math.Clamp(len, 0, 1024));
            _deleteProgram(p);
            return 0;
        }
        return p;
    }

    void BindAttrib(int p, int index, string name)
    {
        var bytes = System.Text.Encoding.ASCII.GetBytes(name + "\0");
        fixed (byte* q = bytes)
            _bindAttribLocation(p, index, q);
    }

    int Shader(int type, string src, ref string? error)
    {
        int s = _createShader(type);
        var bytes = System.Text.Encoding.UTF8.GetBytes(src + "\0");
        fixed (byte* q = bytes)
        {
            byte* arr = q;
            _shaderSource(s, 1, &arr, null);
        }
        _compileShader(s);
        int ok;
        _getShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (ok != 0)
            return s;
        byte* log = stackalloc byte[1024];
        int len;
        _getShaderInfoLog(s, 1024, &len, log);
        error = Marshal.PtrToStringAnsi((nint)log, Math.Clamp(len, 0, 1024));
        _deleteShader(s);
        return 0;
    }

    void Load(GlInterface gl)
    {
        nint F(string name, bool required = true)
        {
            nint p = gl.GetProcAddress(name);
            if (p == 0 && required)
                throw new InvalidOperationException("missing " + name);
            return p;
        }
        _viewport = (delegate* unmanaged<int, int, int, int, void>)F("glViewport");
        _clearColor = (delegate* unmanaged<float, float, float, float, void>)F("glClearColor");
        _clear = (delegate* unmanaged<int, void>)F("glClear");
        _enable = (delegate* unmanaged<int, void>)F("glEnable");
        _disable = (delegate* unmanaged<int, void>)F("glDisable");
        _depthFunc = (delegate* unmanaged<int, void>)F("glDepthFunc");
        _useProgram = (delegate* unmanaged<int, void>)F("glUseProgram");
        _enableAttrib = (delegate* unmanaged<int, void>)F("glEnableVertexAttribArray");
        _disableAttrib = (delegate* unmanaged<int, void>)F("glDisableVertexAttribArray");
        _compileShader = (delegate* unmanaged<int, void>)F("glCompileShader");
        _linkProgram = (delegate* unmanaged<int, void>)F("glLinkProgram");
        _deleteShader = (delegate* unmanaged<int, void>)F("glDeleteShader");
        _deleteProgram = (delegate* unmanaged<int, void>)F("glDeleteProgram");
        _attrib1f = (delegate* unmanaged<int, float, void>)F("glVertexAttrib1f");
        _attrib3f = (delegate* unmanaged<int, float, float, float, void>)F("glVertexAttrib3f");
        _genBuffers = (delegate* unmanaged<int, int*, void>)F("glGenBuffers");
        _deleteBuffers = (delegate* unmanaged<int, int*, void>)F("glDeleteBuffers");
        _bindBuffer = (delegate* unmanaged<int, int, void>)F("glBindBuffer");
        _attachShader = (delegate* unmanaged<int, int, void>)F("glAttachShader");
        _bindFramebuffer = (delegate* unmanaged<int, int, void>)F("glBindFramebuffer");
        _bufferData = (delegate* unmanaged<int, nint, void*, int, void>)F("glBufferData");
        _bufferSubData = (delegate* unmanaged<int, nint, nint, void*, void>)F("glBufferSubData");
        _createShader = (delegate* unmanaged<int, int>)F("glCreateShader");
        _createProgram = (delegate* unmanaged<int>)F("glCreateProgram");
        _shaderSource = (delegate* unmanaged<int, int, byte**, int*, void>)F("glShaderSource");
        _getShaderiv = (delegate* unmanaged<int, int, int*, void>)F("glGetShaderiv");
        _getProgramiv = (delegate* unmanaged<int, int, int*, void>)F("glGetProgramiv");
        _getShaderInfoLog = (delegate* unmanaged<int, int, int*, byte*, void>)F("glGetShaderInfoLog");
        _getProgramInfoLog = (delegate* unmanaged<int, int, int*, byte*, void>)F("glGetProgramInfoLog");
        _bindAttribLocation = (delegate* unmanaged<int, int, byte*, void>)F("glBindAttribLocation");
        _getUniformLocation = (delegate* unmanaged<int, byte*, int>)F("glGetUniformLocation");
        _uniformMatrix4fv = (delegate* unmanaged<int, int, byte, float*, void>)F("glUniformMatrix4fv");
        _uniformMatrix3fv = (delegate* unmanaged<int, int, byte, float*, void>)F("glUniformMatrix3fv");
        _uniform1f = (delegate* unmanaged<int, float, void>)F("glUniform1f");
        _uniform2f = (delegate* unmanaged<int, float, float, void>)F("glUniform2f");
        _uniform3f = (delegate* unmanaged<int, float, float, float, void>)F("glUniform3f");
        _attribPointer = (delegate* unmanaged<int, int, int, byte, int, nint, void>)F("glVertexAttribPointer");
        _drawArrays = (delegate* unmanaged<int, int, int, void>)F("glDrawArrays");
        _drawElements = (delegate* unmanaged<int, int, int, nint, void>)F("glDrawElements");
        _getString = (delegate* unmanaged<int, byte*>)F("glGetString");
        // facoltative: i vertex array object servono solo nei contesti "core"
        _genVertexArrays = (delegate* unmanaged<int, int*, void>)F("glGenVertexArrays", false);
        _deleteVertexArrays = (delegate* unmanaged<int, int*, void>)F("glDeleteVertexArrays", false);
        _bindVertexArray = (delegate* unmanaged<int, void>)F("glBindVertexArray", false);
    }
}
