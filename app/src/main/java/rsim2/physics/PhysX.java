package rsim2.physics;

import de.fabmax.physxjni.Loader;
import org.lwjgl.system.MemoryStack;
import physx.PxTopLevelFunctions;
import physx.common.PxDefaultAllocator;
import physx.common.PxDefaultCpuDispatcher;
import physx.common.PxDefaultErrorCallback;
import physx.common.PxFoundation;
import physx.common.PxTolerancesScale;
import physx.common.PxBoundedData;
import physx.common.PxVec3;
import physx.cooking.PxConvexFlagEnum;
import physx.cooking.PxConvexFlags;
import physx.cooking.PxConvexMeshDesc;
import physx.cooking.PxCookingParams;
import physx.geometry.PxConvexMesh;
import physx.physics.PxPhysics;
import physx.support.PxArray_PxVec3;

public final class PhysX {
    private static PhysX instance;
    private static Throwable loadError;

    private final PxFoundation foundation;
    private final PxPhysics physics;
    private final PxDefaultCpuDispatcher dispatcher;
    private final PxCookingParams cookingParams;
    private final PxTolerancesScale tolerances;

    private PhysX() {
        Loader.load();
        int version = PxTopLevelFunctions.getPHYSICS_VERSION();
        foundation = PxTopLevelFunctions.CreateFoundation(version, new PxDefaultAllocator(), new PxDefaultErrorCallback());
        tolerances = new PxTolerancesScale();
        physics = PxTopLevelFunctions.CreatePhysics(version, foundation, tolerances);
        PxTopLevelFunctions.InitExtensions(physics);
        dispatcher = PxTopLevelFunctions.DefaultCpuDispatcherCreate(Math.max(1, Math.min(4, Runtime.getRuntime().availableProcessors() - 1)));
        cookingParams = new PxCookingParams(tolerances);
    }

    public static synchronized PhysX get() {
        if (instance == null && loadError == null) {
            try {
                instance = new PhysX();
                System.out.println("[PhysX] Loaded PhysX " + versionString());
            } catch (Throwable t) {
                loadError = t;
                System.err.println("[PhysX] Native runtime unavailable: " + t);
            }
        }
        return instance;
    }

    public static synchronized Throwable getLoadError() {
        return loadError;
    }

    private static String versionString() {
        int v = PxTopLevelFunctions.getPHYSICS_VERSION();
        return ((v >> 24) & 0xff) + "." + ((v >> 16) & 0xff) + "." + ((v >> 8) & 0xff);
    }

    public PxPhysics physics() {
        return physics;
    }

    public PxDefaultCpuDispatcher dispatcher() {
        return dispatcher;
    }

    public PxConvexMesh cookConvex(float[] points) {
        int count = points.length / 3;
        if (count < 4) return null;
        PxArray_PxVec3 array = new PxArray_PxVec3(count);
        PxBoundedData data = new PxBoundedData();
        PxConvexMeshDesc desc = new PxConvexMeshDesc();
        try (MemoryStack stack = MemoryStack.stackPush()) {
            for (int i = 0; i < count; i++) {
                array.set(i, PxVec3.createAt(stack, MemoryStack::nmalloc, points[i * 3], points[i * 3 + 1], points[i * 3 + 2]));
            }
            data.setCount(count);
            data.setStride(PxVec3.SIZEOF);
            data.setData(array.begin());
            desc.setPoints(data);
            PxConvexFlags flags = PxConvexFlags.createAt(stack, MemoryStack::nmalloc, (short) 0);
            flags.raise(PxConvexFlagEnum.eCOMPUTE_CONVEX);
            flags.raise(PxConvexFlagEnum.eQUANTIZE_INPUT);
            flags.raise(PxConvexFlagEnum.eSHIFT_VERTICES);
            desc.setFlags(flags);
            return PxTopLevelFunctions.CreateConvexMesh(cookingParams, desc);
        } catch (Throwable t) {
            return null;
        } finally {
            desc.destroy();
            data.destroy();
            array.destroy();
        }
    }
}
