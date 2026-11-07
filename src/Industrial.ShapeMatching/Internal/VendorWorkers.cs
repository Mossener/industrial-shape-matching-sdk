using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Runtime.ExceptionServices;

namespace Industrial.ShapeMatching.Internal;

// A bounded resident team; overlapping calls keep independent Parallel.For.
internal sealed class VendorWorkers : IDisposable
{
    internal static readonly VendorWorkers Shared = new();
    internal static int RecommendedThreads => Math.Clamp(Environment.ProcessorCount, 1, 12);
    readonly object gate = new();
    readonly List<Thread> workers = [];
    readonly int[][] accumulators = new int[16][];
    readonly Dictionary<(int Slot, Type Element), Array> buffers = new();
    long bufferBytes;
    VendorVoteMatch.Scene[]? preparedScenes;
    int preparedWidth,preparedHeight,preparedDepth;
    byte[]? preparedGray,preparedResponse,preparedResponseWeights;

    void InvalidatePrepared()
    { preparedScenes=null;preparedGray=null;preparedResponse=null;preparedResponseWeights=null; }

    bool TryRetainedBytes(int slot,int length,out byte[]? result)
    {
        var key=(slot,typeof(byte));buffers.TryGetValue(key,out var prior);
        long previous=prior?.Length??0;
        if(length<1||bufferBytes-previous+length>16*1024*1024){result=null;return false;}
        result=Buffer<byte>(slot,length,1);return true;
    }

    internal VendorVoteMatch.Scene[]? TryPreparedScene(byte[] gray,int width,int height,int depth)
    {
        if(preparedScenes is null||preparedGray is null||width!=preparedWidth||height!=preparedHeight||depth!=preparedDepth
            ||(long)width*height>gray.Length||!gray.AsSpan(0,width*height).SequenceEqual(preparedGray))return null;
        // Wrappers are call-owned; underlying maps stay exclusively leased.
        return preparedScenes.Select(s=>new VendorVoteMatch.Scene{Width=s.Width,Height=s.Height,Code=s.Code,Magnitude=s.Magnitude}).ToArray();
    }

    internal void RememberPreparedScene(byte[] gray,int width,int height,int depth,VendorVoteMatch.Scene[] scenes,CancellationToken cancellation)
    {
        cancellation.ThrowIfCancellationRequested();
        InvalidatePrepared();
        if(!TryRetainedBytes(26,checked(width*height),out var snapshot))return;
        // Every map must be the resident buffer, never an unaccounted fallback allocation.
        for(int i=0;i<scenes.Length;i++){
            if(!buffers.TryGetValue((8+i,typeof(byte)),out var code)||!ReferenceEquals(code,scenes[i].Code))return;
            if(i==0&&(!buffers.TryGetValue((16,typeof(float)),out var magnitude)||!ReferenceEquals(magnitude,scenes[i].Magnitude)))return;
        }
        gray.AsSpan(0,width*height).CopyTo(snapshot);cancellation.ThrowIfCancellationRequested();
        preparedWidth=width;preparedHeight=height;preparedDepth=depth;preparedGray=snapshot;
        preparedScenes=scenes.Select(s=>new VendorVoteMatch.Scene{Width=s.Width,Height=s.Height,Code=s.Code,Magnitude=s.Magnitude}).ToArray();
    }

    internal bool TryPreparedResponses(VendorVoteMatch.Scene scene,byte[] weights)
    {
        if(preparedScenes is null||preparedResponse is null||preparedResponseWeights is null
            ||!ReferenceEquals(preparedScenes[^1].Code,scene.Code)||!weights.AsSpan().SequenceEqual(preparedResponseWeights))return false;
        scene.Responses=preparedResponse;scene.ResponseWeights=weights;return true;
    }

    internal void RememberPreparedResponses(VendorVoteMatch.Scene scene,byte[] weights,CancellationToken cancellation)
    {
        cancellation.ThrowIfCancellationRequested();
        if(preparedScenes is null||scene.Responses is null||!ReferenceEquals(preparedScenes[^1].Code,scene.Code)
            ||!buffers.TryGetValue((17,typeof(byte)),out var response)||!ReferenceEquals(response,scene.Responses)
            ||!TryRetainedBytes(27,weights.Length,out var snapshot))return;
        weights.AsSpan().CopyTo(snapshot);cancellation.ThrowIfCancellationRequested();
        preparedResponse=scene.Responses;preparedResponseWeights=snapshot;
    }

    bool leased, accepting = true, stopped;
    long generation;
    Action<int, int>? job;
    CancellationToken token;
    ExceptionDispatchInfo? error;
    int next, count, active, pending;

    internal Lease? TryLease(int threads)
    {
        threads = Math.Clamp(threads, 1, 16);
        lock (gate)
        {
            if (!accepting || leased) return null;
            while (workers.Count < threads - 1)
            {
                int worker = workers.Count + 1;
                long seen = generation;
                var thread = new Thread(() => Worker(worker, seen), 512 * 1024)
                { IsBackground = true, Name = "CKVision A search " + worker };
                thread.Start(); workers.Add(thread);
            }
            leased = true;
            return new Lease(this, threads);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    void Worker(int worker, long seen)
    {
        using var qos = new MatchingThreadQuality();
        lock (gate)
        {
            for (;;)
            {
                while (!stopped && generation == seen) Monitor.Wait(gate);
                if (stopped) return;
                seen = generation;
                if (worker >= active) continue;
                Monitor.Exit(gate);
                try { Execute(worker); }
                finally { Monitor.Enter(gate); if (--pending == 0) Monitor.PulseAll(gate); }
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    void Execute(int worker)
    {
        try
        {
            while (Volatile.Read(ref error) is null)
            {
                token.ThrowIfCancellationRequested();
                int index = Interlocked.Increment(ref next);
                if (index >= count) break;
                job!(index, worker);
            }
        }
        catch (Exception failure)
        { Interlocked.CompareExchange(ref error, ExceptionDispatchInfo.Capture(failure), null); }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    void Run(int threads, int size, Action<int, int> action, CancellationToken cancellation)
    {
        if (size <= 0) { cancellation.ThrowIfCancellationRequested(); return; }
        lock (gate)
        {
            job = action; token = cancellation; error = null; next = -1; count = size;
            active = Math.Min(threads, size); pending = active - 1;
            generation++; Monitor.PulseAll(gate);
        }
        using var qos = new MatchingThreadQuality();
        Execute(0);
        ExceptionDispatchInfo? failure;
        lock (gate)
        {
            while (pending != 0) Monitor.Wait(gate);
            failure = error; job = null; token = default; error = null;
        }
        failure?.Throw();
    }

    int[] Accumulator(int worker, int length)
    {
        // At most 4 MiB per worker; oversized scenes use transient storage.
        if (length > 1024 * 1024) return new int[length];
        var buffer = accumulators[worker];
        if (buffer is null || buffer.Length < length) accumulators[worker] = buffer = new int[length];
        return buffer;
    }

    T[] Buffer<T>(int slot, int length, int elementBytes)
    {
        // Any caller may overwrite a returned resident scratch buffer.
        if(slot>=1&&slot<=3||slot>=8&&slot<=11||slot==16||slot==26)InvalidatePrepared();
        else if(slot==17||slot==27){preparedResponse=null;preparedResponseWeights=null;}
        var key = (slot, typeof(T));
        if (buffers.TryGetValue(key, out var old) && old.Length == length) return (T[])old;
        long bytes = (long)length * elementBytes, prior = old is null ? 0 : (long)old.Length * elementBytes;
        var value = new T[length];
        if (bufferBytes - prior + bytes <= 16 * 1024 * 1024)
        { buffers[key] = value; bufferBytes += bytes - prior; }
        return value;
    }

    byte[]? TryResponseBuffer(int length)
    {
        var key = (17, typeof(byte));
        buffers.TryGetValue(key, out var old);
        long prior = old is null ? 0 : old.Length;
        if (length < 1 || length > 12 * 1024 * 1024 || bufferBytes - prior + length > 16 * 1024 * 1024) return null;
        return Buffer<byte>(17, length, 1);
    }

    internal sealed class Lease(VendorWorkers owner, int threads) : IDisposable
    {
        VendorWorkers? team = owner;
        internal void Run(int count, Action<int, int> action, CancellationToken token) =>
            (team ?? throw new ObjectDisposedException(nameof(Lease))).Run(threads, count, action, token);
        internal int[] Accumulator(int worker, int length) =>
            (team ?? throw new ObjectDisposedException(nameof(Lease))).Accumulator(worker, length);
        internal VendorVoteMatch.Scene[]? TryPreparedScene(byte[] gray,int width,int height,int depth)
            =>(team??throw new ObjectDisposedException(nameof(Lease))).TryPreparedScene(gray,width,height,depth);
        internal void RememberPreparedScene(byte[] gray,int width,int height,int depth,VendorVoteMatch.Scene[] scenes,CancellationToken token)
            =>(team??throw new ObjectDisposedException(nameof(Lease))).RememberPreparedScene(gray,width,height,depth,scenes,token);
        internal bool TryPreparedResponses(VendorVoteMatch.Scene scene,byte[] weights)
            =>(team??throw new ObjectDisposedException(nameof(Lease))).TryPreparedResponses(scene,weights);
        internal void RememberPreparedResponses(VendorVoteMatch.Scene scene,byte[] weights,CancellationToken token)
            =>(team??throw new ObjectDisposedException(nameof(Lease))).RememberPreparedResponses(scene,weights,token);
        internal byte[]? TryResponseBuffer(int length) =>
            (team ?? throw new ObjectDisposedException(nameof(Lease))).TryResponseBuffer(length);
        internal T[] Buffer<T>(int slot, int length, int elementBytes) =>
            (team ?? throw new ObjectDisposedException(nameof(Lease))).Buffer<T>(slot, length, elementBytes);
        public void Dispose()
        {
            var value = Interlocked.Exchange(ref team, null);
            if (value is null) return;
            lock (value.gate) { value.leased = false; Monitor.PulseAll(value.gate); }
        }
    }

    internal void WarmUp(int threads = 4)
    {
        using var lease = TryLease(threads);
        if (lease is null) return;
        for (int worker = 0; worker < Math.Clamp(threads, 1, 16); worker++) lease.Accumulator(worker, 4096);
        lease.Run(threads, (_, _) => { }, CancellationToken.None);
    }

    public void Dispose()
    {
        Thread[] join;
        lock (gate)
        {
            accepting = false;
            while (leased) Monitor.Wait(gate);
            if (stopped) return;
            stopped = true; job = null; token = default; Array.Clear(accumulators); InvalidatePrepared(); buffers.Clear(); bufferBytes = 0;
            join = workers.ToArray(); Monitor.PulseAll(gate);
        }
        foreach (var thread in join) thread.Join();
    }
}

// Windows may lower scheduling QoS for fully occluded windows. Request
// execution-speed QoS only for the actual matching threads, preserving normal
// priority/affinity and restoring the caller's prior policy on return.
internal sealed class MatchingThreadQuality : IDisposable
{
    [StructLayout(LayoutKind.Sequential)] struct State { internal uint Version, ControlMask, StateMask; }
    [DllImport("kernel32.dll")] static extern IntPtr GetCurrentThread();
    [DllImport("kernel32.dll", SetLastError = true)] [return: MarshalAs(UnmanagedType.Bool)]
    static extern bool GetThreadInformation(IntPtr thread, int kind, ref State state, uint size);
    [DllImport("kernel32.dll", SetLastError = true)] [return: MarshalAs(UnmanagedType.Bool)]
    static extern bool SetThreadInformation(IntPtr thread, int kind, in State state, uint size);
    readonly State previous;
    readonly bool restore;
    internal MatchingThreadQuality()
    {
        if (!OperatingSystem.IsWindows()) return;
        try {
            var saved = new State { Version = 1 };
            if (!GetThreadInformation(GetCurrentThread(), 3, ref saved, 12)) return;
            previous = saved;
            var requested = previous; requested.Version = 1; requested.ControlMask |= 1; requested.StateMask &= ~1u;
            restore = SetThreadInformation(GetCurrentThread(), 3, in requested, 12);
        } catch (EntryPointNotFoundException) { }
    }
    public void Dispose() { if (restore) SetThreadInformation(GetCurrentThread(), 3, in previous, 12); }
}
