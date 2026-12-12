import fs from "fs";
import { network } from "hardhat";

async function main() {
    const rawOrder = process.env.ORDER_JSON;
    if (!rawOrder) throw new Error("ORDER_JSON es obligatorio.");
    const order = JSON.parse(rawOrder);
    if (!order.customer?.wallet || !order.metadataUri) {
        throw new Error("El pedido requiere customer.wallet y metadataUri.");
    }

    const deployments = JSON.parse(fs.readFileSync("deployments.json", "utf8"));
    const { ethers } = await network.connect();
    const [robot] = await ethers.getSigners();
    if (!ethers.isAddress(order.customer.wallet)) throw new Error("Wallet de cliente inválida.");

    const finance: any = await ethers.getContractAt("RobotFinance", deployments.robotFinance, robot);
    const nft: any = await ethers.getContractAt("RobotNFT", deployments.robotNFT, robot);
    const price = ethers.parseEther(order.payment?.amount || "500");

    const created = await (await finance.crearServicio(
        order.customer.wallet,
        "Retrato robótico 30x30",
        `Pedido web ${order.jobId}; marcador ${order.drawing?.marker || "Negro"}`
    )).wait();
    const serviceLog = created.logs.map((log: any) => {
        try { return finance.interface.parseLog(log); } catch { return null; }
    }).find((log: any) => log?.name === "EstadoServicioActualizado");
    const serviceId = serviceLog.args[0].toString();

    await (await finance.registrarIngresoServicio(serviceId, price,
        `Pago RBT confirmado en ${order.payment?.transactionHash || "transacción local"}`)).wait();
    await (await finance.actualizarEstadoServicio(serviceId, 1)).wait(); // EnProceso
    await (await finance.actualizarEstadoServicio(serviceId, 2)).wait(); // Finalizado

    const mintReceipt = await (await nft.emitirCertificado(
        order.customer.wallet,
        serviceId,
        `Retrato robótico terminado. Pedido ${order.jobId}.`,
        order.metadataUri
    )).wait();
    const nftLog = mintReceipt.logs.map((log: any) => {
        try { return nft.interface.parseLog(log); } catch { return null; }
    }).find((log: any) => log?.name === "NFTEmitido");
    const nftId = nftLog.args[0].toString();
    await (await finance.asociarNFTServicio(serviceId, nftId)).wait();

    // El retrato consume materiales. Si quedan bajo el mínimo, el contrato
    // compra la diferencia y transfiere RBT al proveedor registrado.
    const automaticPurchases: any[] = [];
    for (const materialName of deployments.inventory || []) {
        await (await finance.actualizarCantidadMaterial(materialName, 1)).wait();
        const evaluation = await finance.evaluarCompraMaterial(materialName);
        if (evaluation[0]) {
            const purchase = await (await finance.comprarMaterial(materialName)).wait();
            automaticPurchases.push({
                material: materialName,
                quantity: evaluation[1].toString(),
                amount: ethers.formatEther(evaluation[2]),
                transactionHash: purchase.hash,
            });
        }
    }

    // Cada cinco retratos se simula una revisión/mantenimiento preventivo.
    let maintenance: any = null;
    if (BigInt(serviceId) % 5n === 0n) {
        const maintenanceCost = ethers.parseEther("20");
        const receipt = await (await finance.registrarGastoServicio(
            serviceId, maintenanceCost, 3,
            "Mantenimiento preventivo automático cada 5 retratos.",
            deployments.maintenanceWallet
        )).wait();
        maintenance = {
            amount: ethers.formatEther(maintenanceCost),
            transactionHash: receipt.hash,
            provider: deployments.maintenanceWallet,
        };
    }

    const inventory = [];
    for (const materialName of deployments.inventory || []) {
        const material = await finance.obtenerMaterial(materialName);
        inventory.push({ name: materialName, quantity: material.cantidad.toString(), minimum: material.stockMinimo.toString() });
    }

    console.log("RESULT_JSON=" + JSON.stringify({
        serviceId,
        nftId,
        mintTransactionHash: mintReceipt.hash,
        nftContract: deployments.robotNFT,
        automation: { automaticPurchases, maintenance, inventory },
    }));
}

main().catch((error) => { console.error(error); process.exitCode = 1; });
