import fs from "fs";
import { network } from "hardhat";

async function main() {
    const deployments = JSON.parse(fs.readFileSync("deployments.json", "utf8"));
    const { ethers } = await network.connect();
    const [robot] = await ethers.getSigners();
    const finance: any = await ethers.getContractAt("RobotFinance", deployments.robotFinance, robot);
    const token: any = await ethers.getContractAt("RobotToken", deployments.robotToken, robot);
    const balance = await finance.obtenerBalance();
    const inventory = [];
    for (const name of deployments.inventory || []) {
        const material = await finance.obtenerMaterial(name);
        inventory.push({ name, quantity: material.cantidad.toString(), minimum: material.stockMinimo.toString(), cost: ethers.formatEther(material.costoUnitario), supplier: material.proveedor });
    }
    console.log("RESULT_JSON=" + JSON.stringify({
        robotWallet: deployments.robotWallet,
        rbtBalance: ethers.formatEther(await token.balanceOf(deployments.robotWallet)),
        income: ethers.formatEther(balance[0]),
        expenses: ethers.formatEther(balance[1]),
        netWorth: ethers.formatEther(balance[2]),
        supplierWallet: deployments.supplierWallet,
        maintenanceWallet: deployments.maintenanceWallet,
        inventory,
    }));
}
main().catch((error) => { console.error(error); process.exitCode = 1; });
